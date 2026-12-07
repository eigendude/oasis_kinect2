// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#include "bridge/va_color_opencl.h"

#ifdef KINECT_VA_COLOR
#include "bridge/image_transforms_opencl.h"
#include <gtest/gtest.h>
#include <libfreenect2/packet_pipeline.h>
#include <array>
#include <cstring>

namespace
{
using Pixel = std::array<unsigned char, 4>;

class Chart : public libfreenect2::VaapiSurfaceFrame
{
public:
  explicit Chart(VADisplay display) : display_(display)
  {
    VASurfaceAttrib attr{};
    attr.type = VASurfaceAttribPixelFormat;
    attr.flags = VA_SURFACE_ATTRIB_SETTABLE;
    attr.value.type = VAGenericValueTypeInteger;
    attr.value.value.i = VA_FOURCC_ARGB;
    if (vaCreateSurfaces(display_, VA_RT_FORMAT_RGB32, width, height, &surface_, 1, &attr, 1) !=
        VA_STATUS_SUCCESS)
      throw std::runtime_error("Cannot allocate ARGB test surface");
  }
  ~Chart() override
  {
    vaDestroySurfaces(display_, &surface_, 1);
  }
  VADisplay display() const override
  {
    return display_;
  }
  VASurfaceID surface() const override
  {
    return surface_;
  }
  bool readBGRX() override
  {
    return false;
  }
  void quarantine() override
  {
    quarantined = true;
  }
  bool quarantined = false;

  void write(Pixel value)
  {
    VAImage image{};
    ASSERT_EQ(VA_STATUS_SUCCESS, vaDeriveImage(display_, surface_, &image));
    ASSERT_EQ(VA_FOURCC_ARGB, image.format.fourcc);
    void *mapped = nullptr;
    ASSERT_EQ(VA_STATUS_SUCCESS, vaMapBuffer(display_, image.buf, &mapped));
    auto *bytes = static_cast<unsigned char *>(mapped) + image.offsets[0];
    for (size_t y = 0; y < height; ++y)
      for (size_t x = 0; x < width; ++x)
        std::memcpy(bytes + y * image.pitches[0] + x * value.size(), value.data(), value.size());
    ASSERT_EQ(VA_STATUS_SUCCESS, vaUnmapBuffer(display_, image.buf));
    ASSERT_EQ(VA_STATUS_SUCCESS, vaDestroyImage(display_, image.image_id));
    ASSERT_EQ(VA_STATUS_SUCCESS, vaSyncSurface(display_, surface_));
  }

private:
  VADisplay display_;
  VASurfaceID surface_ = VA_INVALID_SURFACE;
};

clCreateFromVA_APIMediaSurfaceINTEL_fn realImport;
clEnqueueReleaseVA_APIMediaSurfacesINTEL_fn realRelease;
int imports;
bool rejectImport, failRelease;

cl_mem CL_API_CALL countedImport(cl_context context, cl_mem_flags flags, VASurfaceID *surface,
                                 cl_uint plane, cl_int *error)
{
  ++imports;
  if (rejectImport)
  {
    *error = CL_IMAGE_FORMAT_NOT_SUPPORTED;
    return nullptr;
  }
  return realImport(context, flags, surface, plane, error);
}

cl_int CL_API_CALL checkedRelease(cl_command_queue queue, cl_uint count, const cl_mem *objects,
                                  cl_uint waitCount, const cl_event *waitList, cl_event *event)
{
  // Leave the actual driver and display usable after the injected failure.
  const auto status = realRelease(queue, count, objects, waitCount, waitList, event);
  return failRelease && status == CL_SUCCESS ? CL_INVALID_OPERATION : status;
}

void *CL_API_CALL resolve(cl_platform_id platform, const char *name)
{
  auto *entry = clGetExtensionFunctionAddressForPlatform(platform, name);
  if (entry && std::strcmp(name, "clCreateFromVA_APIMediaSurfaceINTEL") == 0)
  {
    realImport = reinterpret_cast<decltype(realImport)>(entry);
    return reinterpret_cast<void *>(&countedImport);
  }
  if (entry && std::strcmp(name, "clEnqueueReleaseVA_APIMediaSurfacesINTEL") == 0)
  {
    realRelease = reinterpret_cast<decltype(realRelease)>(entry);
    return reinterpret_cast<void *>(&checkedRelease);
  }
  return entry;
}

TEST(KinectVaColor, OwnsPackedCapturesReusesImportsAndQuarantinesFailedRelease)
{
  libfreenect2::CpuPacketPipeline pipeline;
  auto display = libfreenect2::getVaapiDisplay(pipeline);
  if (!display)
    GTEST_SKIP() << "No VA JPEG decoder display";
  auto device = ImageTransformsOpenCL::selectGpu(-1);
  auto extensions = device.getInfo<CL_DEVICE_EXTENSIONS>();
  if (extensions.find("cl_intel_va_api_media_sharing") == std::string::npos)
    GTEST_SKIP() << "Selected GPU lacks Intel VA media sharing";
  Chart chart(display);
  const Pixel first{24, 33, 207, 255}, second{82, 202, 33, 255};
  const size_t offset = (chart.width * 150 + 160) * first.size();
  {
    VaColorOpenCL bridge(display, device, resolve);
    imports = 0;
    chart.write(first);
    auto oldFrame = bridge.copy(chart);
    ASSERT_NE(nullptr, oldFrame());
    chart.write(second); // same surface slot, new capture
    auto newFrame = bridge.copy(chart);
    ASSERT_NE(nullptr, newFrame());
    EXPECT_EQ(1, imports);
    cl::CommandQueue consumer(bridge.context(), device);
    Pixel pixels{};
    ASSERT_EQ(CL_SUCCESS,
              consumer.enqueueReadBuffer(oldFrame, CL_TRUE, offset, sizeof(pixels), pixels.data()));
    EXPECT_EQ(first, pixels);
    ASSERT_EQ(CL_SUCCESS,
              consumer.enqueueReadBuffer(newFrame, CL_TRUE, offset, sizeof(pixels), pixels.data()));
    EXPECT_EQ(second, pixels);
  }
  {
    VaColorOpenCL bridge(display, device, resolve);
    imports = 0;
    rejectImport = true;
    EXPECT_EQ(nullptr, bridge.copy(chart)());
    rejectImport = false;
    EXPECT_EQ(nullptr, bridge.copy(chart)()); // no repeated imports after unsupported format
    EXPECT_EQ(1, imports);
    EXPECT_FALSE(chart.quarantined);
  }
  {
    VaColorOpenCL bridge(display, device, resolve);
    failRelease = true;
    EXPECT_THROW(bridge.copy(chart), std::runtime_error);
    failRelease = false;
    EXPECT_TRUE(chart.quarantined);
  }
}
} // namespace
#endif
