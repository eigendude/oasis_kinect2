// SPDX-License-Identifier: Apache-2.0

#include <kinect2_registration/kinect2_registration.h>
#include <kinect2_registration/opencl_input.h>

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
  cl::Device device;
  for(const auto &platform : platforms)
  {
    std::vector<cl::Device> devices;
    const auto status = platform.getDevices(CL_DEVICE_TYPE_ALL, &devices);
    ASSERT_TRUE(status == CL_SUCCESS || status == CL_DEVICE_NOT_FOUND) << status;
    if(!devices.empty() && !device())
      device = devices.front();
  }
  if(!device())
    GTEST_SKIP() << "No OpenCL device";

  auto logger = rclcpp::get_logger("test_registration");
  std::unique_ptr<DepthRegistration> backend(DepthRegistration::New(logger, DepthRegistration::OPENCL));
  ASSERT_TRUE(backend);
  auto *shared = dynamic_cast<OpenCLRegistrationInput *>(backend.get());
  ASSERT_NE(nullptr, shared);
  cl::Context context(device);
  ASSERT_TRUE(shared->useContext(context, device, 0));
  const cv::Size size(64, 48);
  const cv::Mat intrinsics(cv::Matx33d(50, 0, 32, 0, 50, 24, 0, 0, 1));
  ASSERT_TRUE(backend->init(logger, intrinsics, size, intrinsics, size, cv::Mat::zeros(1, 5, CV_64F),
                            cv::Mat::eye(3, 3, CV_64F), cv::Mat::zeros(3, 1, CV_64F), 0.5f, 12.0f, 0));
  cv::Mat first, second;
  ASSERT_TRUE(backend->registerDepth(logger, cv::Mat(size, CV_16U, cv::Scalar(1000)), first));
  const cv::Mat expected = first.clone();
  ASSERT_GT(cv::countNonZero(expected), 0);
  ASSERT_TRUE(backend->registerDepth(logger, cv::Mat(size, CV_16U, cv::Scalar(2200)), second));
  ASSERT_GT(cv::countNonZero(second != expected), 0);
  ASSERT_EQ(0, cv::countNonZero(first != expected));
  cv::Mat samples(size, CV_16U, cv::Scalar(1000)), fromDevice;
  cl::Buffer buffer(context, CL_MEM_READ_WRITE, samples.total()*samples.elemSize());
  cl::CommandQueue producer(context, device);
  cl::Event ready;
  ASSERT_EQ(CL_SUCCESS, producer.enqueueWriteBuffer(buffer, CL_FALSE, 0, samples.total()*samples.elemSize(),
                                                    samples.data, nullptr, &ready));
  ASSERT_EQ(CL_SUCCESS, producer.flush());
  std::vector<uint16_t> backing(size.area());
  fromDevice = cv::Mat(size, CV_16U, backing.data());
  ASSERT_TRUE(shared->registerBuffer(logger, buffer, ready, fromDevice));
  EXPECT_EQ(backing.data(), reinterpret_cast<uint16_t *>(fromDevice.data));
  EXPECT_EQ(0, cv::countNonZero(fromDevice != expected));
  cl::Context other(device);
  cl::Buffer foreign(other, CL_MEM_READ_WRITE, samples.total()*samples.elemSize());
  EXPECT_FALSE(shared->registerBuffer(logger, foreign, ready, fromDevice));
  cl::Buffer tooSmall(context, CL_MEM_READ_WRITE, sizeof(uint16_t));
  EXPECT_FALSE(shared->registerBuffer(logger, tooSmall, ready, fromDevice));
  backend.reset();
  EXPECT_EQ(0, cv::countNonZero(first != expected));
}
