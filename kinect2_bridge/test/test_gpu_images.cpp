// SPDX-License-Identifier: Apache-2.0
#include "bridge/image_transforms_opencl.h"

#include <array>
#include <limits>

#include <gtest/gtest.h>
#include <opencv2/imgproc.hpp>

namespace
{
std::pair<cv::Mat, cv::Mat> makeMaps(cv::Size target, int scale)
{
  cv::Mat coords(target, CV_32FC2), xy, fractions;
  for (int y = 0; y < target.height; ++y)
    for (int x = 0; x < target.width; ++x)
      coords.at<cv::Vec2f>(y, x) = {scale * x - 2.0f + ((x + 3 * y) % 32) / 32.0f,
                                    scale * y + ((7 * x + y) % 32) / 32.0f};
  cv::convertMaps(coords, cv::noArray(), xy, fractions, CV_16SC2);
  return {xy, fractions};
}
} // namespace

TEST(OpenCLKinectImages, MatchesOpenCVColorGeometryMonoAndNumericDepth)
{
  std::vector<cl::Platform> platforms;
  const cl_int status = cl::Platform::get(&platforms);
#ifdef CL_PLATFORM_NOT_FOUND_KHR
  if (status == CL_PLATFORM_NOT_FOUND_KHR)
    GTEST_SKIP() << "No OpenCL platform";
#endif
  ASSERT_EQ(CL_SUCCESS, status);
  bool available = false;
  for (const auto& platform : platforms)
  {
    std::vector<cl::Device> devices;
    platform.getDevices(CL_DEVICE_TYPE_GPU, &devices);
    for (const auto& device : devices)
      available |=
          device.getInfo<CL_DEVICE_AVAILABLE>() && device.getInfo<CL_DEVICE_COMPILER_AVAILABLE>();
  }
  if (!available)
    GTEST_SKIP() << "No OpenCL GPU with compiler";

  const cv::Size hd(48, 32), qhd(24, 16), sd(32, 24);
  const auto hdMap = makeMaps(hd, 1), qhdMap = makeMaps(qhd, 2), irMap = makeMaps(sd, 1);
  ImageTransformsOpenCL gpu(-1, hdMap.first, hdMap.second, qhdMap.first, qhdMap.second, irMap.first,
                            irMap.second);
  ASSERT_TRUE(gpu.device().getInfo<CL_DEVICE_TYPE>() & CL_DEVICE_TYPE_GPU);
  auto queue = gpu.makeQueue();
  cv::RNG rng(1701);
  cv::Mat sdk(hd, CV_8UC4);
  rng.fill(sdk, cv::RNG::UNIFORM, 0, 256);
  const auto input = gpu.upload(sdk);
  cv::Mat mirrored;
  cv::flip(sdk, mirrored, 1);
  using View = ImageTransformsOpenCL::View;
  for (bool rgbx : {false, true})
  {
    cv::Mat bgr;
    cv::cvtColor(mirrored, bgr, rgbx ? cv::COLOR_RGBA2BGR : cv::COLOR_BGRA2BGR);
    cv::Mat nativeReference, nativeStorage(hd, CV_8UC3);
    cv::cvtColor(sdk, nativeReference, rgbx ? cv::COLOR_RGBA2BGR : cv::COLOR_BGRA2BGR);
    const auto *backing = nativeStorage.data;
    gpu.color(queue, input, rgbx, hd, View::SensorNative, &nativeStorage, nullptr);
    EXPECT_EQ(backing, nativeStorage.data);
    EXPECT_EQ(0, cv::norm(nativeReference, nativeStorage, cv::NORM_INF));
    std::array<cv::Mat, 4> expected;
    expected[0] = bgr;
    cv::resize(bgr, expected[1], qhd, 0, 0, cv::INTER_AREA);
    cv::remap(bgr, expected[2], hdMap.first, hdMap.second, cv::INTER_AREA);
    cv::remap(bgr, expected[3], qhdMap.first, qhdMap.second, cv::INTER_AREA);
    for (size_t i = 0; i < expected.size(); ++i)
    {
      SCOPED_TRACE(i);
      cv::Mat pixels, mono, refMono;
      gpu.color(queue, input, rgbx, hd, static_cast<View>(i), &pixels, &mono);
      cv::cvtColor(expected[i], refMono, cv::COLOR_BGR2GRAY);
      EXPECT_EQ(0, cv::norm(expected[i], pixels, cv::NORM_INF));
      EXPECT_EQ(0, cv::norm(refMono, mono, cv::NORM_INF));
      cv::Mat independent;
      gpu.color(queue, input, rgbx, hd, static_cast<View>(i), nullptr, &independent);
      EXPECT_EQ(0, cv::norm(refMono, independent, cv::NORM_INF));
    }
  }

  cv::Mat scalar(sd, CV_32F);
  rng.fill(scalar, cv::RNG::UNIFORM, -1000, 70000);
  scalar.at<float>(1, 1) = std::numeric_limits<float>::quiet_NaN();
  scalar.at<float>(2, 2) = 1234.5f;
  scalar.at<float>(3, 3) = 1235.5f;
  const auto samples = gpu.upload(scalar);
  cv::Mat unmirrored, raw;
  scalar.convertTo(unmirrored, CV_16U);
  cv::flip(unmirrored, raw, 1);
  cl::Buffer prepared;
  cl::Event ready;
  gpu.scalar(queue, samples, true, nullptr, nullptr, &prepared, &ready);
  auto consumer = gpu.makeQueue();
  cl::vector<cl::Event> wait{ready};
  cv::Mat fromDevice(sd, CV_16U);
  ASSERT_EQ(CL_SUCCESS, consumer.enqueueReadBuffer(prepared, CL_TRUE, 0,
      fromDevice.total()*fromDevice.elemSize(), fromDevice.data, &wait));
  EXPECT_EQ(0, cv::norm(raw, fromDevice, cv::NORM_INF));
  for (bool depth : {false, true})
  {
    cv::Mat pixels, rect, expected;
    gpu.scalar(queue, samples, depth, &pixels, &rect);
    cv::remap(raw, expected, irMap.first, irMap.second, depth ? cv::INTER_NEAREST : cv::INTER_AREA);
    EXPECT_EQ(0, cv::norm(raw, pixels, cv::NORM_INF));
    SCOPED_TRACE(depth);
    EXPECT_EQ(0, cv::norm(expected, rect, cv::NORM_INF));
    if(depth)
    {
      cv::Mat rawRgb, rectRgb;
      gpu.scalar(queue, samples, true, nullptr, nullptr, nullptr, nullptr, &rawRgb, &rectRgb);
      auto checkPreview = [](const cv::Mat &depthMm, const cv::Mat &rgb) {
        cv::Mat gray, reference;
        cv::convertScaleAbs(depthMm, gray, 255.0 / 4500);
        cv::applyColorMap(gray, reference, cv::COLORMAP_VIRIDIS);
        cv::cvtColor(reference, reference, cv::COLOR_BGR2RGB);
        reference.setTo(cv::Scalar::all(0), gray == 0);
        EXPECT_EQ(0, cv::norm(reference, rgb, cv::NORM_INF));
      };
      checkPreview(raw, rawRgb);
      checkPreview(expected, rectRgb);
    }
  }
}
