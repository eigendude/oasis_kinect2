// SPDX-License-Identifier: Apache-2.0

#include "bridge/kinect2_bridge.h"
#include "fake_device.h"

#include <gtest/gtest.h>
#include <kinect2_registration/kinect2_registration.h>
#include <rclcpp/rclcpp.hpp>

#include <cstring>
#include <future>
#include <unistd.h>

using namespace std::chrono_literals;
using libfreenect2::Frame;
using Info = sensor_msgs::msg::CameraInfo;
using Image = sensor_msgs::msg::Image;

class Kinect2BridgeTestDriver : public Kinect2Bridge
{
public:
  Kinect2BridgeTestDriver(rclcpp::Node &node, DeviceState &deviceState)
    : Kinect2Bridge(node), deviceState(deviceState) {}

  bool interruptWorkers = false;
  size_t workersStarted = 0;
  auto statusTimer() const { return checkTimer; }
  auto frameTimer() const { return mainTimer; }

  bool reaped() const { return threads.empty() && !tfPublisher.joinable() && !device; }
  bool acquisitionLocksAvailable()
  {
    std::unique_lock color(colorStream.acquisition, std::try_to_lock);
    std::unique_lock depth(depthStream.acquisition, std::try_to_lock);
    return color && depth;
  }
  bool waitStopped()
  {
    std::unique_lock lock(stateMutex);
    return publicationChanged.wait_for(lock, 5s, [&] { return session != Session::Running; });
  }
  bool waitPublished(bool color, size_t count)
  {
    auto &stream = color ? colorStream : depthStream;
    std::unique_lock lock(stateMutex);
    publicationChanged.wait_for(lock, 5s, [&] { return stream.published >= count || hasFailed(); });
    return stream.published == count;
  }
  size_t depthAcquired()
  {
    std::lock_guard lock(depthStream.acquisition);
    return depthStream.received;
  }
  void setDepthRegistration(std::unique_ptr<DepthRegistration> backend)
  {
    std::lock_guard lock(lockRegLowRes);
    depthRegLowRes = std::move(backend);
  }

  // Exercise the same cache fill, SDK registration and conversion as a
  // worker, with a new color frame arriving between registration and use.
  void checkRegisteredColor()
  {
    const cv::Mat depth(sizeIr, CV_32F, cv::Scalar(1000));
    std::vector<Status> requested(COUNT, UNSUBCRIBED);
    std::vector<cv::Mat> images(COUNT);
    requested[COLOR_SD_RECT] = RAW;
    processIrDepth(depth, images, requested);
    EXPECT_EQ(UNSUBCRIBED, requested[COLOR_SD_RECT]);
    EXPECT_TRUE(images[COLOR_SD_RECT].empty());

    requested[COLOR_SD_RECT] = RAW;
    Frame input(sizeColor.width, sizeColor.height, 4);
    libfreenect2::FrameMap frames{{Frame::Color, &input}};
    cv::Mat pixels(sizeColor, CV_8UC4, input.data);
    pixels.setTo(cv::Scalar(17, 42, 91, 0));
    input.format = Frame::BGRX;
    copyColor(frames, images, requested);
    Frame first(sizeIr.width, sizeIr.height, 4);
    const auto format = registerColor(depth, first);

    input.format = Frame::RGBX;
    pixels.setTo(cv::Scalar(81, 32, 14, 0));
    copyColor(frames, images, requested);
    EXPECT_EQ(Frame::BGRX, format);
    EXPECT_EQ(cv::Vec4b(17, 42, 91, 0), cv::Mat(sizeIr, CV_8UC4, first.data).at<cv::Vec4b>(200, 200));
    processIrDepth(depth, images, requested);
    EXPECT_EQ(RAW, requested[COLOR_SD_RECT]);
    EXPECT_EQ(cv::Vec3b(14, 32, 81), images[COLOR_SD_RECT].at<cv::Vec3b>(200, 200));
  }

private:
  std::unique_ptr<libfreenect2::Freenect2Device> openDevice(
      std::string &sensor, const std::string &, int32_t) override
  {
    sensor = "test";
    return std::make_unique<FakeDevice>(deviceState);
  }
  std::thread startWorker(size_t id) override
  {
    if(interruptWorkers && id == 1)
      throw std::runtime_error("Injected thread creation failure");
    ++workersStarted;
    return Kinect2Bridge::startWorker(id);
  }
  DeviceState &deviceState;
};

namespace
{
void fire(const rclcpp::TimerBase::SharedPtr &timer)
{
  const auto call = timer->call();
  ASSERT_TRUE(call);
  timer->execute_callback(call);
}

class TestFrame : public Frame
{
public:
  TestFrame(Frame::Type type, std::function<void()> released)
    : Frame(type == Color ? 1920 : 512, type == Color ? 1080 : 424, 4), released(std::move(released))
  {
    format = type == Color ? BGRX : Float;
  }
  ~TestFrame() override { if(released) released(); }

private:
  std::function<void()> released;
};

void deliver(libfreenect2::FrameListener &listener, Frame::Type type, std::unique_ptr<Frame> frame)
{
  ASSERT_TRUE(listener.onNewFrame(type, frame.get()));
  frame.release(); // ownership accepted by the actual SDK listener
}

void depthPair(DeviceState &state, float value = 1000, std::function<void()> released = {})
{
  auto ir = std::make_unique<TestFrame>(Frame::Ir, nullptr);
  auto depth = std::make_unique<TestFrame>(Frame::Depth, std::move(released));
  cv::Mat(424, 512, CV_32F, depth->data).setTo(value);
  deliver(*state.depthListener, Frame::Ir, std::move(ir));
  deliver(*state.depthListener, Frame::Depth, std::move(depth));
}

class BridgeTest : public ::testing::Test
{
protected:
  static void SetUpTestSuite() { rclcpp::init(0, nullptr); }
  static void TearDownTestSuite() { rclcpp::shutdown(); }
  DeviceState hardware;
  std::shared_ptr<rclcpp::Node> node;
  std::unique_ptr<Kinect2BridgeTestDriver> bridge;

  void makeBridge(int workers = 1)
  {
    node.reset(); // finish unregistering the previous fixture node before reusing its name
    auto options = rclcpp::NodeOptions().append_parameter_override("worker_threads", workers)
                                       .append_parameter_override("publish_tf", true);
#ifdef DEPTH_REG_CPU
    options.append_parameter_override("reg_method", "cpu");
#endif
    node = std::make_shared<rclcpp::Node>("bridge_test", "/kinect_test_" + std::to_string(getpid()), options);
    bridge = std::make_unique<Kinect2BridgeTestDriver>(*node, hardware);
  }
  template<typename Message>
  auto subscribe(const std::string &path)
  {
    return node->create_subscription<Message>("kinect2/" + path, 4, [](const Message &) {});
  }
};

TEST_F(BridgeTest, StopBeforeStartAndRestartRejection)
{
  makeBridge();
  bridge->stop();
  bridge->stop();
  EXPECT_TRUE(bridge->reaped());
  EXPECT_FALSE(bridge->start());
  EXPECT_EQ(0, hardware.destroyed);
}

TEST_F(BridgeTest, PartialStartupCleansExactlyOnce)
{
  for(int stage = 0; stage < 4; ++stage)
  {
    SCOPED_TRACE(stage);
    hardware = DeviceState{};
    makeBridge(3);
    hardware.startOK = stage != 0;
    hardware.paramsOK = stage != 1;
    if(stage == 2)
      node->set_parameter(rclcpp::Parameter("reg_method", "unavailable"));
    bridge->interruptWorkers = stage == 3;
    EXPECT_FALSE(bridge->start());
    EXPECT_TRUE(bridge->hasFailed());
    EXPECT_TRUE(bridge->reaped());
    EXPECT_EQ(stage == 3 ? 1u : 0u, bridge->workersStarted);
    EXPECT_FALSE(bridge->start());
    bridge->stop();
    bridge.reset();
    EXPECT_EQ(stage == 0 ? 0 : 1, hardware.stops);
    EXPECT_EQ(1, hardware.closes);
    EXPECT_EQ(1, hardware.destroyed);
  }
}

TEST_F(BridgeTest, OwnerUnwindsWithAStartedBridge)
{
  makeBridge(2);
  ASSERT_TRUE(bridge->start());
  EXPECT_FALSE(bridge->start());
  auto timer = bridge->frameTimer();
  EXPECT_THROW({
    auto owner = std::move(bridge);
    throw std::runtime_error("Owner leaving after startup");
  }, std::runtime_error);
  EXPECT_TRUE(timer->is_canceled());
  EXPECT_EQ(1, hardware.closes);
  EXPECT_EQ(1, hardware.destroyed);
}

TEST_F(BridgeTest, InvalidColorReleasesTheMapAndAcquisitionLock)
{
  for(bool badStatus : {false, true})
  {
    hardware = DeviceState{};
    makeBridge();
    ASSERT_TRUE(bridge->start());
    auto info = subscribe<Info>("hd/camera_info");
    fire(bridge->statusTimer());
    ASSERT_TRUE(hardware.color);
    auto released = std::make_shared<std::atomic<int>>(0);
    auto frame = std::make_unique<TestFrame>(Frame::Color, [released] { ++*released; });
    frame->status = badStatus ? 1 : 0;
    frame->format = badStatus ? Frame::BGRX : Frame::Gray;
    deliver(*hardware.colorListener, Frame::Color, std::move(frame));
    ASSERT_TRUE(bridge->waitStopped());
    EXPECT_TRUE(bridge->hasFailed());
    EXPECT_TRUE(bridge->acquisitionLocksAvailable());
    fire(bridge->frameTimer()); // the executor also reaps an otherwise loaded failed component
    EXPECT_TRUE(bridge->reaped());
    bridge.reset();
    EXPECT_EQ(1, released->load());
  }
}

TEST_F(BridgeTest, OneWorkerFollowsCameraInfoSubscriptionsAndStopsWithoutFrames)
{
  makeBridge();
  ASSERT_TRUE(bridge->start());
  fire(bridge->statusTimer());
  EXPECT_EQ(0, hardware.starts);
  auto color = subscribe<Info>("qhd/camera_info");
  fire(bridge->statusTimer());
  ASSERT_TRUE(hardware.color);
  EXPECT_FALSE(hardware.depth);
  for(size_t n = 1; n <= 2; ++n)
  {
    fire(bridge->frameTimer());
    deliver(*hardware.colorListener, Frame::Color, std::make_unique<TestFrame>(Frame::Color, nullptr));
    ASSERT_TRUE(bridge->waitPublished(true, n));
  }
  fire(bridge->frameTimer()); // leave color pending, without another color frame
  color.reset();
  auto depth = subscribe<Info>("sd/camera_info");
  fire(bridge->statusTimer());
  ASSERT_TRUE(hardware.depth);
  EXPECT_FALSE(hardware.color);
  for(size_t n = 1; n <= 2; ++n)
  {
    fire(bridge->frameTimer());
    depthPair(hardware);
    ASSERT_TRUE(bridge->waitPublished(false, n));
  }
  depth.reset();
  fire(bridge->statusTimer());
  EXPECT_FALSE(hardware.depth);
  color = subscribe<Info>("hd/camera_info");
  fire(bridge->statusTimer());
  EXPECT_TRUE(hardware.color);
  bridge->stop(); // an enabled stream with no ready frame
  EXPECT_TRUE(bridge->reaped());
  EXPECT_FALSE(bridge->hasFailed());
}

TEST_F(BridgeTest, DispatchedAndExecutingCallbacksSurviveUnload)
{
  makeBridge();
  ASSERT_TRUE(bridge->start());
  auto info = subscribe<Info>("sd/camera_info");
  auto status = bridge->statusTimer();
  auto main = bridge->frameTimer();
  auto delayedCall = status->call();
  ASSERT_TRUE(delayedCall);

  std::promise<void> entered, stopping, resume;
  auto release = resume.get_future();
  hardware.onStartStreams = [&] {
    entered.set_value();
    return release.wait_for(5s) == std::future_status::ready;
  };
  auto active = std::async(std::launch::async, [&] { fire(status); });
  ASSERT_EQ(std::future_status::ready, entered.get_future().wait_for(5s));
  auto stop = std::async(std::launch::async, [&] { stopping.set_value(); bridge->stop(); });
  stopping.get_future().wait();
  EXPECT_EQ(std::future_status::timeout, stop.wait_for(0s));
  resume.set_value();
  active.get();
  stop.get();
  bridge.reset();
  EXPECT_TRUE(status->is_canceled());
  EXPECT_TRUE(main->is_canceled());
  status->execute_callback(delayedCall); // executor retained the timer and call data
  EXPECT_EQ(1, hardware.starts);
  EXPECT_EQ(1, hardware.closes);
}

TEST_F(BridgeTest, TimerFailureReapsWithoutStoppingTheRosContext)
{
  makeBridge();
  ASSERT_TRUE(bridge->start());
  auto color = subscribe<Info>("hd/camera_info");
  hardware.onStartStreams = [] { return false; };
  auto status = bridge->statusTimer();
  fire(status);
  EXPECT_TRUE(bridge->hasFailed());
  EXPECT_TRUE(bridge->reaped());
  EXPECT_TRUE(status->is_canceled());
  EXPECT_TRUE(rclcpp::ok());
}

TEST_F(BridgeTest, QueuedFramesReturnToThePoolBeforeDeviceDestruction)
{
  makeBridge();
  ASSERT_TRUE(bridge->start());
  int released = 0;
  auto returnToPool = [&] { EXPECT_EQ(0, hardware.destroyed); ++released; };
  deliver(*hardware.colorListener, Frame::Color, std::make_unique<TestFrame>(Frame::Color, returnToPool));
  // The public wait API cannot retrieve a partial IR/depth pair.
  deliver(*hardware.depthListener, Frame::Ir, std::make_unique<TestFrame>(Frame::Ir, returnToPool));
  hardware.onDestroy = [&] {
    EXPECT_EQ(2, released);
    auto late = std::make_unique<TestFrame>(Frame::Depth, nullptr);
    const bool accepted = hardware.depthListener->onNewFrame(Frame::Depth, late.get());
    if(accepted)
      late.release();
    EXPECT_FALSE(accepted);
  };
  bridge->stop();
  EXPECT_EQ(2, released);
  EXPECT_EQ(1, hardware.destroyed);
}

TEST_F(BridgeTest, RegisteredColorRequiresValidPixelsAndSnapshotsTheirFormat)
{
  makeBridge();
  ASSERT_TRUE(bridge->start());
  bridge->checkRegisteredColor();
}

class PausedRegistration : public DepthRegistration
{
public:
  std::promise<void> entered;
  std::promise<bool> resume;
  bool emptyOutput = false;

private:
  bool init(rclcpp::Logger &, int) override { return true; }
  bool registerDepth(rclcpp::Logger &, const cv::Mat &, cv::Mat &output) override
  {
    auto result = resume.get_future();
    entered.set_value();
    if(result.wait_for(10s) != std::future_status::ready || !result.get())
      return false;
    if(!emptyOutput)
      output = cv::Mat(540, 960, CV_16U, cv::Scalar(1000));
    return true;
  }
};

TEST_F(BridgeTest, LaterFrameWaitsForItsPredecessorOrCancellation)
{
  enum Outcome { Success, Failure, InvalidOutput, Stop };
  for(Outcome outcome : {Success, Failure, InvalidOutput, Stop})
  {
    SCOPED_TRACE(outcome);
    hardware = DeviceState{};
    makeBridge(2);
    ASSERT_TRUE(bridge->start());
    auto backend = std::make_unique<PausedRegistration>();
    backend->emptyOutput = outcome == InvalidOutput;
    auto &pause = *backend;
    auto entered = pause.entered.get_future();
    bridge->setDepthRegistration(std::move(backend));

    auto raw = subscribe<Image>("sd/image_depth");
    auto registered = subscribe<Image>("qhd/image_depth_rect");
    fire(bridge->statusTimer());
    depthPair(hardware);
    ASSERT_EQ(std::future_status::ready, entered.wait_for(5s));

    // Frame 0 is processing outside acquisition. Frame 1 requests only
    // raw depth, so it can prepare its message while frame 0 is blocked.
    registered.reset();
    fire(bridge->statusTimer());
    fire(bridge->frameTimer());
    std::promise<void> copied;
    depthPair(hardware, 2000, [&] { copied.set_value(); });
    ASSERT_EQ(std::future_status::ready, copied.get_future().wait_for(5s));
    EXPECT_EQ(2u, bridge->depthAcquired());
    EXPECT_TRUE(bridge->waitPublished(false, 0));

    if(outcome == Stop)
    {
      auto stop = std::async(std::launch::async, [&] { bridge->stop(); });
      EXPECT_TRUE(bridge->waitStopped());
      pause.resume.set_value(true);
      stop.get();
    }
    else
    {
      pause.resume.set_value(outcome != Failure);
      if(outcome != Success)
        EXPECT_TRUE(bridge->waitStopped());
      else
      {
        ASSERT_TRUE(bridge->waitPublished(false, 2));
        rclcpp::WaitSet wait;
        wait.add_subscription(raw);
        for(uint16_t expected : {1000, 2000})
        {
          ASSERT_EQ(rclcpp::WaitResultKind::Ready, wait.wait(5s).kind());
          Image image;
          rclcpp::MessageInfo info;
          ASSERT_TRUE(raw->take(image, info));
          ASSERT_GE(image.data.size(), sizeof(uint16_t));
          uint16_t pixel;
          std::memcpy(&pixel, image.data.data(), sizeof(pixel));
          EXPECT_EQ(expected, pixel);
        }
      }
      bridge->stop();
    }
    EXPECT_TRUE(bridge->reaped());
    EXPECT_EQ(outcome == Failure || outcome == InvalidOutput, bridge->hasFailed());
    EXPECT_TRUE(bridge->waitPublished(false, outcome == Success ? 2 : 0));
    bridge.reset();
  }
}
}
