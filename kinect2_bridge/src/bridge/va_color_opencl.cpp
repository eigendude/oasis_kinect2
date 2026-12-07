// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "va_color_opencl.h"
#ifdef KINECT_VA_COLOR
#include "opencl_checks.h"

#include <algorithm>
#include <vector>

namespace
{
template <typename Function>
Function extension(VaColorOpenCL::Resolve resolve, cl_platform_id platform, const char *name)
{
  auto function = reinterpret_cast<Function>(resolve(platform, name));
  if (!function)
    throw std::runtime_error(std::string("Missing VA sharing function ") + name);
  return function;
}
} // namespace

VaColorOpenCL::VaColorOpenCL(VADisplay display, const cl::Device &device, Resolve resolve, const cl::Context &shared)
    : display_(display)
{
  const cl_platform_id platform = device.getInfo<CL_DEVICE_PLATFORM>()();
  const auto match = extension<clGetDeviceIDsFromVA_APIMediaAdapterINTEL_fn>(
      resolve, platform, "clGetDeviceIDsFromVA_APIMediaAdapterINTEL");
  cl_uint count = 0;
  checkCl(match(platform, CL_VA_API_DISPLAY_INTEL, display_, CL_PREFERRED_DEVICES_FOR_VA_API_INTEL,
                0, nullptr, &count),
          "match VA display");
  std::vector<cl_device_id> matches(count);
  if (!count)
    throw std::runtime_error("No OpenCL GPU matches the VA display");
  checkCl(match(platform, CL_VA_API_DISPLAY_INTEL, display_, CL_PREFERRED_DEVICES_FOR_VA_API_INTEL,
                count, matches.data(), nullptr),
          "enumerate VA-matched devices");
  if (std::find(matches.begin(), matches.end(), device()) == matches.end())
    throw std::runtime_error("Selected OpenCL GPU does not match the VA decoder");
  import_ = extension<decltype(import_)>(resolve, platform, "clCreateFromVA_APIMediaSurfaceINTEL");
  acquire_ =
      extension<decltype(acquire_)>(resolve, platform, "clEnqueueAcquireVA_APIMediaSurfacesINTEL");
  release_ =
      extension<decltype(release_)>(resolve, platform, "clEnqueueReleaseVA_APIMediaSurfacesINTEL");
  const cl_context_properties properties[] = {CL_CONTEXT_PLATFORM,
                                              reinterpret_cast<cl_context_properties>(platform),
                                              CL_CONTEXT_VA_API_DISPLAY_INTEL,
                                              reinterpret_cast<cl_context_properties>(display_),
                                              CL_CONTEXT_INTEROP_USER_SYNC,
                                              CL_TRUE,
                                              0};
  cl_int error;
  if(shared())
  {
    const auto props = shared.getInfo<CL_CONTEXT_PROPERTIES>();
    bool matched = false;
    for(size_t i = 0; i + 1 < props.size(); i += 2)
      if(props[i] == CL_CONTEXT_VA_API_DISPLAY_INTEL &&
         props[i + 1] == reinterpret_cast<cl_context_properties>(display_))
        matched = true;
    if(!matched)
      throw std::runtime_error("Shared decoder context does not own this VA display");
    context_ = shared;
  }
  else
  {
    context_ = cl::Context(device, properties, nullptr, nullptr, &error);
    checkCl(error, "create VA-matched OpenCL context");
  }
  queue_ = cl::CommandQueue(context_, device, 0, &error);
  checkCl(error, "create VA import queue");
}

cl::Buffer VaColorOpenCL::copy(libfreenect2::VaapiSurfaceFrame &frame)
{
  if (!available_)
    return {};
  auto buffer = copySurface(frame);
  if (!buffer())
  {
    // Some drivers retain a descriptor after an unsupported import. Use
    // host BGRX for this capture and do not retry that import every frame.
    available_ = false;
    imported_.clear();
  }
  return buffer;
}

cl::Buffer VaColorOpenCL::copySurface(libfreenect2::VaapiSurfaceFrame &frame)
{
  // SDK's frame contract has already synchronized its completed VA write.
  if (frame.display() != display_)
    return {};
  auto surface = frame.surface();
  cl_int error;
  auto found = imported_.find(surface);
  if (found == imported_.end())
  {
    cl::Image2D image(import_(context_(), CL_MEM_READ_ONLY, &surface, 0, &error));
    if (error != CL_SUCCESS || !image())
      return {};
    cl_image_format format{};
    size_t width = 0, height = 0, pixel = 0;
    if (clGetImageInfo(image(), CL_IMAGE_FORMAT, sizeof(format), &format, nullptr) != CL_SUCCESS ||
        clGetImageInfo(image(), CL_IMAGE_WIDTH, sizeof(width), &width, nullptr) != CL_SUCCESS ||
        clGetImageInfo(image(), CL_IMAGE_HEIGHT, sizeof(height), &height, nullptr) != CL_SUCCESS ||
        clGetImageInfo(image(), CL_IMAGE_ELEMENT_SIZE, sizeof(pixel), &pixel, nullptr) !=
            CL_SUCCESS ||
        width != frame.width || height != frame.height || pixel != 4 ||
        format.image_channel_order != CL_RGBA || format.image_channel_data_type != CL_UNORM_INT8)
      return {};

    found = imported_.emplace(surface, std::move(image)).first;
  }

  const auto &image = found->second;
  const auto width = frame.width, height = frame.height;
  cl::Buffer output(context_, CL_MEM_READ_WRITE, width * height * 4, nullptr, &error);
  if (error != CL_SUCCESS)
    return {};
  const auto handle = image();
  if (acquire_(queue_(), 1, &handle, 0, nullptr, nullptr) != CL_SUCCESS)
    return {};
  // No throwing calls after acquisition. Always return ownership to VA, even
  // if the device-to-device copy failed. Success releases the frame for reuse
  // and makes the finished device buffer visible to every consumer queue.
  const size_t origin[3] = {0, 0, 0}, region[3] = {width, height, 1};
  cl_event copied = nullptr;
  const cl_int enqueued = clEnqueueCopyImageToBuffer(queue_(), handle, output(), origin, region, 0,
                                                     0, nullptr, &copied);
  cl_event released = nullptr;
  const cl_int returned = release_(queue_(), 1, &handle, 0, nullptr, &released);
  const cl_int releaseStatus = returned == CL_SUCCESS ? clWaitForEvents(1, &released) : returned;
  if (released)
    clReleaseEvent(released);
  const cl_int copyStatus = enqueued == CL_SUCCESS ? clWaitForEvents(1, &copied) : enqueued;
  if (copied)
    clReleaseEvent(copied);
  if (releaseStatus != CL_SUCCESS)
  {
    frame.quarantine();
    clFinish(queue_());
    throw std::runtime_error("OpenCL could not release the Kinect VA surface");
  }
  if (copyStatus != CL_SUCCESS)
    return {};
  return output;
}
#endif
