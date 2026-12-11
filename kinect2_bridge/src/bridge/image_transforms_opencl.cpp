// SPDX-License-Identifier: Apache-2.0
#include "image_transforms_opencl.h"
#include "depth_viridis.h"
#include "opencl_checks.h"

#include <opencv2/imgproc.hpp>

#include <vector>

namespace
{
const char source[] =
#include "image_transforms.cl.inc"
;

template<class... Args>
cl::Event dispatch(const cl::Program &program, const cl::CommandQueue &queue,
              const char *name, cv::Size size, const Args &...args)
{
  // Workers may use the same program concurrently. Each enqueue owns its
  // argument list, and OpenCL retains the buffers until execution finishes.
  cl_int error;
  cl::Kernel kernel(program, name, &error);
  checkCl(error, name);
  cl_uint i = 0;
  (checkCl(kernel.setArg(i++, args), name), ...);
  cl::Event complete;
  checkCl(queue.enqueueNDRangeKernel(kernel, cl::NullRange, cl::NDRange(size.width, size.height),
                                     cl::NullRange, nullptr, &complete), name);
  return complete;
}

cl::Buffer output(const cl::Context &context, cv::Mat *mat, cv::Size size, int type)
{
  if(!mat)
    return {};
  mat->create(size, type);
  cl_int error;
  cl::Buffer buffer(context, CL_MEM_WRITE_ONLY, mat->total() * mat->elemSize(), nullptr, &error);
  checkCl(error, "allocate Kinect output");
  return buffer;
}

void read(const cl::CommandQueue &queue, const cl::Buffer &buffer, cv::Mat *mat)
{
  if(mat)
    checkCl(queue.enqueueReadBuffer(buffer, CL_TRUE, 0, mat->total() * mat->elemSize(), mat->data),
            "read Kinect image");
}
}

cl::Device ImageTransformsOpenCL::selectGpu(int deviceIndex)
{
  std::vector<cl::Platform> platforms;
  checkCl(cl::Platform::get(&platforms), "enumerate OpenCL platforms");
  int index = 0;
  for(const auto &platform : platforms)
  {
    std::vector<cl::Device> devices;
    const auto error = platform.getDevices(CL_DEVICE_TYPE_ALL, &devices);
    if(error == CL_DEVICE_NOT_FOUND)
      continue;
    checkCl(error, "enumerate OpenCL devices");
    for(const auto &device : devices)
    {
      const int current = index++; // Same platform/device indexing as the decoder and registration.
      if(deviceIndex >= 0 && current != deviceIndex)
        continue;
      if((device.getInfo<CL_DEVICE_TYPE>() & CL_DEVICE_TYPE_GPU) &&
         device.getInfo<CL_DEVICE_AVAILABLE>() && device.getInfo<CL_DEVICE_COMPILER_AVAILABLE>())
        return device;
    }
  }
  throw std::runtime_error("No available OpenCL GPU with compiler at device index " + std::to_string(deviceIndex));
}

ImageTransformsOpenCL::ImageTransformsOpenCL(int deviceIndex, const cv::Mat &hdXY, const cv::Mat &hdFrac,
                                             const cv::Mat &qhdXY, const cv::Mat &qhdFrac,
                                             const cv::Mat &irXY, const cv::Mat &irFrac)
  : ImageTransformsOpenCL(selectGpu(deviceIndex), {}, hdXY, hdFrac, qhdXY, qhdFrac, irXY, irFrac)
{
}

ImageTransformsOpenCL::ImageTransformsOpenCL(const cl::Device &device, const cl::Context &context,
                                             const cv::Mat &hdXY, const cv::Mat &hdFrac,
                                             const cv::Mat &qhdXY, const cv::Mat &qhdFrac,
                                             const cv::Mat &irXY, const cv::Mat &irFrac)
  : device_(device), context_(context)
{
  cl_int error;
  if(!context_())
  {
    context_ = cl::Context(device_, nullptr, nullptr, nullptr, &error);
    checkCl(error, "create Kinect image GPU context");
  }
  program_ = cl::Program(context_, std::string(source), false, &error);
  checkCl(error, "create Kinect image GPU program");
  error = program_.build({device_}, "-cl-std=CL1.2");
  if(error != CL_SUCCESS)
    throw std::runtime_error("Build Kinect image GPU kernels: " + program_.getBuildInfo<CL_PROGRAM_BUILD_LOG>(device_));
  hd_ = makeMap(hdXY, hdFrac);
  qhd_ = makeMap(qhdXY, qhdFrac);
  ir_ = makeMap(irXY, irFrac);

  // OpenCV HAL implementations differ in how they round a fixed-point
  // nearest map. Resolve the actual CPU path once using 16-bit coordinate
  // planes, the same type as depth. Zero encodes the constant border.
  cv::Mat x(ir_.size, CV_16UC1), y(ir_.size, CV_16UC1);
  for(int row = 0; row < x.rows; ++row)
    for(int col = 0; col < x.cols; ++col)
    {
      x.at<uint16_t>(row, col) = col + 1;
      y.at<uint16_t>(row, col) = row + 1;
    }
  cv::Mat nx, ny, nearest(ir_.size, CV_16SC2);
  cv::remap(x, nx, irXY, irFrac, cv::INTER_NEAREST);
  cv::remap(y, ny, irXY, irFrac, cv::INTER_NEAREST);
  for(int row = 0; row < nearest.rows; ++row)
    for(int col = 0; col < nearest.cols; ++col)
      nearest.at<cv::Vec2s>(row, col) = cv::Vec2s(nx.at<uint16_t>(row, col) - 1, ny.at<uint16_t>(row, col) - 1);
  depthNearest_ = upload(nearest);
}

cl::Buffer ImageTransformsOpenCL::upload(const cv::Mat &input) const
{
  if(!input.isContinuous() || input.empty())
    throw std::invalid_argument("GPU input must contain packed Kinect pixels");
  cl_int error;
  // CL_MEM_COPY_HOST_PTR finishes copying the source before returning. The
  // SDK listener can safely release its frame as soon as acquisition ends.
  cl::Buffer buffer(context_, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR,
                    input.total()*input.elemSize(), input.data, &error);
  checkCl(error, "upload Kinect pixels");
  return buffer;
}

ImageTransformsOpenCL::Map ImageTransformsOpenCL::makeMap(const cv::Mat &xy, const cv::Mat &frac) const
{
  if(xy.type() != CV_16SC2 || frac.type() != CV_16UC1 || xy.size() != frac.size())
    throw std::invalid_argument("Kinect GPU rectification requires OpenCV fixed-point maps");
  return {upload(xy), upload(frac), xy.size()};
}

cl::CommandQueue ImageTransformsOpenCL::makeQueue() const
{
  cl_int error;
  cl::CommandQueue queue(context_, device_, 0, &error);
  checkCl(error, "create Kinect image GPU queue");
  return queue;
}

void ImageTransformsOpenCL::color(const cl::CommandQueue &queue, const cl::Buffer &input,
                                  bool rgbx, cv::Size sourceSize, View view,
                                  cv::Mat *bgr, cv::Mat *mono) const
{
  if(!bgr && !mono)
    return;
  const auto &map = view == View::RectifiedQHD ? qhd_ : hd_;
  cv::Size size = sourceSize;
  if(view == View::HalfArea)
    size = {sourceSize.width/2, sourceSize.height/2};
  else if(view == View::RectifiedHD || view == View::RectifiedQHD)
    size = map.size;
  auto pixels = output(context_, bgr, size, CV_8UC3);
  auto gray = output(context_, mono, size, CV_8UC1);
  dispatch(program_, queue, "color_view", size, input, sourceSize.width, sourceSize.height,
           static_cast<cl_int>(rgbx), static_cast<cl_int>(view), map.xy, map.fractions, pixels, gray);
  read(queue, pixels, bgr);
  read(queue, gray, mono);
}

void ImageTransformsOpenCL::scalar(const cl::CommandQueue &queue, const cl::Buffer &input,
                                   bool depth, cv::Mat *raw, cv::Mat *rectified, cl::Buffer *prepared,
                                   cl::Event *ready, cv::Mat *rawViridis, cv::Mat *rectifiedViridis) const
{
  if(!raw && !rectified && !prepared && !rawViridis && !rectifiedViridis)
    return;
  cl::Buffer pixels;
  if(prepared)
  {
    cl_int error;
    pixels = cl::Buffer(context_, CL_MEM_READ_WRITE, ir_.size.area() * sizeof(cl_ushort), nullptr, &error);
    checkCl(error, "allocate shared mirrored depth");
    if(raw)
      raw->create(ir_.size, CV_16UC1);
  }
  else
    pixels = output(context_, raw, ir_.size, CV_16UC1);
  auto rect = output(context_, rectified, ir_.size, CV_16UC1);
  auto rawRgb = output(context_, rawViridis, ir_.size, CV_8UC3);
  auto rectRgb = output(context_, rectifiedViridis, ir_.size, CV_8UC3);
  cl::Buffer palette;
  if(rawViridis || rectifiedViridis)
  {
    std::call_once(initViridis_, [&] { viridisTable_ = upload(depthViridisTable()); });
    palette = viridisTable_;
  }
  auto complete = dispatch(program_, queue, "scalar_view", ir_.size, input, static_cast<cl_int>(depth),
           ir_.xy, ir_.fractions, depthNearest_, pixels, rect, palette, rawRgb, rectRgb);
  read(queue, pixels, raw);
  read(queue, rect, rectified);
  read(queue, rawRgb, rawViridis);
  read(queue, rectRgb, rectifiedViridis);
  if(prepared)
  {
    *prepared = std::move(pixels);
    *ready = std::move(complete);
    checkCl(queue.flush(), "flush shared depth producer");
  }
}
