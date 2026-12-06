// SPDX-License-Identifier: Apache-2.0

#include "bridge/color_registration_opencl.h"

#include <gtest/gtest.h>
#include <libfreenect2/registration.h>

#include <algorithm>
#include <cstdint>
#include <cstring>
#include <vector>

TEST(OpenCLColorRegistration, MatchesFilteredFactoryMappingWithIndependentFrameStorage)
{
  std::vector<cl::Platform> platforms;
  const auto status = cl::Platform::get(&platforms);
#ifdef CL_PLATFORM_NOT_FOUND_KHR
  if(status == CL_PLATFORM_NOT_FOUND_KHR)
    GTEST_SKIP() << "No OpenCL platform";
#endif
  ASSERT_EQ(CL_SUCCESS, status);
  std::vector<cl::Device> devices;
  for(const auto &platform : platforms)
  {
    platform.getDevices(CL_DEVICE_TYPE_GPU, &devices);
    if(!devices.empty())
      break;
  }
  if(devices.empty())
    GTEST_SKIP() << "No OpenCL GPU";
  const auto device = devices.front();
  cl_int err = CL_SUCCESS;
  cl::Context context(device, nullptr, nullptr, nullptr, &err);
  ASSERT_EQ(CL_SUCCESS, err);
  cl::CommandQueue queue(context, device, 0, &err);
  ASSERT_EQ(CL_SUCCESS, err);

  libfreenect2::Freenect2Device::IrCameraParams ir{};
  ir.fx = 365; ir.fy = 363; ir.cx = 256; ir.cy = 212;
  ir.k1 = 0.13f; ir.k2 = -0.012f; ir.p1 = 0.001f; ir.p2 = -0.002f;
  libfreenect2::Freenect2Device::ColorCameraParams color{};
  color.fx = 1050; color.fy = 1047; color.cx = 960; color.cy = 540;
  color.mx_x1y0 = 0.21f; color.mx_x1y2 = 0.001f; color.mx_x0y0 = 0.0107f;
  color.my_x0y1 = 0.24f; color.my_x3y0 = -0.0002f;
  color.shift_d = 863; color.shift_m = 17.3f;
  libfreenect2::Registration sdk(ir, color);

  using libfreenect2::Frame;
  Frame rgba(1920, 1080, 4), depth(512, 424, 4), undistorted(512, 424, 4);
  Frame reference(512, 424, 4), unfiltered(512, 424, 4);
  for(size_t i = 0; i < rgba.width * rgba.height; ++i)
  {
    rgba.data[4*i] = i % 251;
    rgba.data[4*i + 1] = (i / 1920) % 239;
    rgba.data[4*i + 2] = i % 199;
    rgba.data[4*i + 3] = 255;
  }
  const size_t count = depth.width * depth.height, bytes = count * 4;
  auto *z = reinterpret_cast<float *>(depth.data);
  for(size_t i = 0; i < count; ++i)
    z[i] = i % 37 == 0 ? 0.0f : (i % 512 < 256 ? 1200.0f : 2500.0f);
  sdk.apply(&rgba, &depth, &undistorted, &reference);
  sdk.apply(&rgba, &depth, &undistorted, &unfiltered, false);
  size_t visible = 0, occluded = 0, invalid = 0;
  for(size_t i = 0; i < count; ++i)
  {
    if(reference.data[4*i + 3])
      ++visible;
    else if(unfiltered.data[4*i + 3])
      ++occluded;
    else
      ++invalid;
  }
  ASSERT_GT(visible, count / 2);
  ASSERT_GT(occluded, 100u);
  ASSERT_GT(invalid, 100u);

  cl::Buffer inputColor(context, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR,
                        rgba.width * rgba.height * 4, rgba.data, &err);
  ASSERT_EQ(CL_SUCCESS, err);
  cl::Buffer inputDepth(context, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR, bytes, depth.data, &err);
  ASSERT_EQ(CL_SUCCESS, err);
  cl::Buffer first, second;
  {
    ColorRegistrationOpenCL registration(context, device, sdk, ir, color);
    first = registration.apply(queue, inputColor, inputDepth);
    std::fill(z, z + count, 0.0f);
    ASSERT_EQ(CL_SUCCESS, queue.enqueueWriteBuffer(inputDepth, CL_TRUE, 0, bytes, depth.data));
    second = registration.apply(queue, inputColor, inputDepth);
  }
  std::vector<uint8_t> pixels(bytes);
  ASSERT_EQ(CL_SUCCESS, queue.enqueueReadBuffer(first, CL_TRUE, 0, bytes, pixels.data()));
  size_t mismatches = 0;
  for(size_t i = 0; i < count; ++i)
    mismatches += std::memcmp(pixels.data() + 4*i, reference.data + 4*i, 4) != 0;
  EXPECT_EQ(0u, mismatches);
  ASSERT_EQ(CL_SUCCESS, queue.enqueueReadBuffer(second, CL_TRUE, 0, bytes, pixels.data()));
  EXPECT_TRUE(std::all_of(pixels.begin(), pixels.end(), [](uint8_t value) { return value == 0; }));
}
