// SPDX-License-Identifier: Apache-2.0

#include <kinect2_registration/kinect2_registration.h>

#include <CL/opencl.hpp>
#include <gtest/gtest.h>
#include <rclcpp/logging.hpp>

#include <memory>
#include <vector>

TEST(OpenCLRegistration, ReturnedPixelsSurviveTheNextFrameAndBackendDestruction)
{
  std::vector<cl::Platform> platforms;
  const auto result = cl::Platform::get(&platforms);
#ifdef CL_PLATFORM_NOT_FOUND_KHR
  if(result == CL_PLATFORM_NOT_FOUND_KHR)
    GTEST_SKIP() << "No OpenCL platform";
#endif
  ASSERT_EQ(CL_SUCCESS, result);
  bool hasDevice = false;
  for(const auto &platform : platforms)
  {
    std::vector<cl::Device> devices;
    const auto status = platform.getDevices(CL_DEVICE_TYPE_ALL, &devices);
    ASSERT_TRUE(status == CL_SUCCESS || status == CL_DEVICE_NOT_FOUND) << status;
    if(!devices.empty())
      hasDevice = true;
  }
  if(!hasDevice)
    GTEST_SKIP() << "No OpenCL device";

  auto logger = rclcpp::get_logger("test_registration");
  std::unique_ptr<DepthRegistration> backend(DepthRegistration::New(logger, DepthRegistration::OPENCL));
  ASSERT_TRUE(backend);
  const cv::Size size(64, 48);
  const cv::Mat intrinsics(cv::Matx33d(50, 0, 32, 0, 50, 24, 0, 0, 1));
  ASSERT_TRUE(backend->init(logger, intrinsics, size, intrinsics, size, cv::Mat::zeros(1, 5, CV_64F),
                            cv::Mat::eye(3, 3, CV_64F), cv::Mat::zeros(3, 1, CV_64F)));
  cv::Mat first, second;
  ASSERT_TRUE(backend->registerDepth(logger, cv::Mat(size, CV_16U, cv::Scalar(1000)), first));
  const cv::Mat expected = first.clone();
  ASSERT_GT(cv::countNonZero(expected), 0);
  ASSERT_TRUE(backend->registerDepth(logger, cv::Mat(size, CV_16U, cv::Scalar(2200)), second));
  ASSERT_GT(cv::countNonZero(second != expected), 0);
  ASSERT_EQ(0, cv::countNonZero(first != expected));
  backend.reset();
  EXPECT_EQ(0, cv::countNonZero(first != expected));
}
