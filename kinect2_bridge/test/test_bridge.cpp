// SPDX-License-Identifier: Apache-2.0

#include "bridge/kinect2_bridge.h"
#include "fake_device.h"
#if defined(KINECT_IMAGE_OPENCL) && defined(LIBFREENECT2_WITH_OPENCL_SUPPORT) && __has_include(<libfreenect2/opencl_depth_frame.hpp>)
#include <libfreenect2/opencl_depth_frame.hpp>
#include <CL/opencl.hpp>
#define TEST_CL_DEPTH_FRAME 1
#endif

#include <gtest/gtest.h>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <image_transport/image_transport.hpp>
#include <kinect2_registration/kinect2_registration.h>
#include <rclcpp/rclcpp.hpp>

#include <cstring>
#include <filesystem>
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
  std::unique_ptr<libfreenect2::PacketPipeline> testPipeline;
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

  void checkPublicationStorage()
  {
    sensor_msgs::msg::Image::UniquePtr message;
    std_msgs::msg::Header header;
    header.frame_id = "test_optical";
    cv::Mat pixels = prepareImage(COLOR_HD, {9, 4}, message);
    pixels.setTo(cv::Scalar(2, 8, 11));
    auto *backing = message->data.data();
    auto *original = message.get();
    finishImage(pixels, header, COLOR_HD, message);
    ASSERT_EQ(original, message.get());
    EXPECT_EQ(backing, message->data.data());
    EXPECT_EQ(27u, message->step);
    EXPECT_EQ("bgr8", message->encoding);
    EXPECT_EQ(header, message->header);
    auto first = std::move(message);
    auto next = prepareImage(COLOR_HD, {9, 4}, message);
    next.setTo(cv::Scalar(41, 42, 43));
    // Simulate a transform replacing its output with a padded view.
    auto padded = next(cv::Rect(2, 0, 5, next.rows));
    finishImage(padded, header, COLOR_HD, message);
    EXPECT_EQ(15u, message->step);
    ASSERT_EQ(60u, message->data.size());
    for(size_t i = 0; i < message->data.size(); i++)
      EXPECT_EQ(41 + i % 3, message->data.data()[i]);
    EXPECT_EQ(2, first->data.data()[0]);
  }

  // Exercise the same cache fill, SDK registration and conversion as a
  // worker, with a new color frame arriving between registration and use.
  void checkRegisteredColor()
  {
    const cv::Mat depth(sizeIr, CV_32F, cv::Scalar(1000));
    std::vector<bool> requested(COUNT, false);
    std::vector<cv::Mat> images(COUNT);
    requested[COLOR_SD_RECT] = true;
    processIrDepth(depth, images, requested);
    EXPECT_FALSE(requested[COLOR_SD_RECT]);
    EXPECT_TRUE(images[COLOR_SD_RECT].empty());

    requested[COLOR_SD_RECT] = true;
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
    EXPECT_TRUE(requested[COLOR_SD_RECT]);
    EXPECT_EQ(cv::Vec3b(14, 32, 81), images[COLOR_SD_RECT].at<cv::Vec3b>(200, 200));
  }

private:
  std::unique_ptr<libfreenect2::Freenect2Device> openDevice(
      std::string &sensor, const std::string &, int32_t) override
  {
    packetPipeline = testPipeline.get();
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
  cv::Mat(424, 512, CV_32F, ir->data).setTo(500);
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

  void makeBridge(int workers = 1, bool nativeColor = false, bool viridis = false)
  {
    node.reset(); // finish unregistering the previous fixture node before reusing its name
    auto options = rclcpp::NodeOptions().append_parameter_override("worker_threads", workers)
                                       .append_parameter_override("publish_tf", true)
                                       .append_parameter_override("publish_native_color", nativeColor)
                                       .append_parameter_override("publish_viridis", viridis);
#ifdef DEPTH_REG_CPU
    options.append_parameter_override("reg_method", "cpu");
#endif
    node = std::make_shared<rclcpp::Node>("bridge_test", "/kinect_test_" + std::to_string(getpid()), options);
    bridge = std::make_unique<Kinect2BridgeTestDriver>(*node, hardware);
  }
  void useCalibrationFixture()
  {
    node->set_parameter(rclcpp::Parameter("calib_path",
        (std::filesystem::path(__FILE__).parent_path() / "calib").string()));
  }
  template<typename Message>
  auto subscribe(const std::string &path)
  {
    return node->create_subscription<Message>("kinect2/" + path, 4, [](const Message &) {});
  }
};

TEST_F(BridgeTest, PublishesOwnedPackedBuffersAndCopiesReallocatedViews)
{
  makeBridge();
  bridge->checkPublicationStorage();
}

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

template<typename Predicate>
bool waitUntil(Predicate ready)
{
  const auto deadline = std::chrono::steady_clock::now() + 4s;
  while(!ready())
  {
    if(std::chrono::steady_clock::now() >= deadline)
      return false;
    std::this_thread::sleep_for(5ms);
  }
  return true;
}

template<typename Message>
bool takeSample(const std::shared_ptr<rclcpp::Subscription<Message>> &subscription, Message &message)
{
  rclcpp::WaitSet wait;
  wait.add_subscription(subscription);
  rclcpp::MessageInfo info;
  const bool ready = wait.wait(4s).kind() == rclcpp::WaitResultKind::Ready;
  wait.remove_subscription(subscription);
  return ready && subscription->take(message, info);
}

void checkLayout(const Image &message, uint32_t width, uint32_t height, const char *encoding,
                 unsigned bytesPerPixel, const char *frame)
{
  EXPECT_EQ(width, message.width);
  EXPECT_EQ(height, message.height);
  EXPECT_EQ(encoding, message.encoding);
  EXPECT_EQ(0, message.is_bigendian);
  EXPECT_EQ(width * bytesPerPixel, message.step);
  EXPECT_EQ(static_cast<size_t>(message.step) * height, message.data.size());
  EXPECT_EQ(frame, message.header.frame_id);
  EXPECT_GT(rclcpp::Time(message.header.stamp).nanoseconds(), 0);
}

#ifdef KINECT_NATIVE_JPEG
TEST_F(BridgeTest, NativeInputReturnsDecodedFramesBeforeClosingTheirPool)
{
  makeBridge(2, true);
  ASSERT_TRUE(bridge->start());
  auto *packets = dynamic_cast<libfreenect2::ColorPacketListener *>(hardware.colorListener);
  ASSERT_NE(nullptr, packets);
  auto jpeg = subscribe<sensor_msgs::msg::CompressedImage>("hd_native/image_color/compressed");
  auto raw = subscribe<Image>("hd_native/image_color");
  ASSERT_TRUE(waitUntil([&] { fire(bridge->statusTimer()); return hardware.color; }));

  std::atomic<int> released{0};
  std::vector<uint8_t> source;
  ASSERT_TRUE(cv::imencode(".jpg", cv::Mat(1080, 1920, CV_8UC3, cv::Scalar(3, 6, 9)), source));
  auto submit = [&](uint32_t sequence, bool deliverDecoded) {
    const libfreenect2::ColorPacketView packet{
        source.data(), source.size(), sequence * 267u, sequence, 1, 1, 1};
    EXPECT_TRUE(packets->onColorPacket(packet));
    if(deliverDecoded)
    {
      auto pixels = std::make_unique<TestFrame>(Frame::Color, [&] { ++released; });
      pixels->timestamp = packet.timestamp;
      pixels->sequence = sequence;
      // A busy SDK listener may decline ownership of this new capture.
      if(hardware.colorListener->onNewFrame(Frame::Color, pixels.get()))
        pixels.release();
    }
  };
  submit(1, false); // decoder failure with no callback
  submit(2, true);
  submit(3, true);
  hardware.onDestroy = [&] { EXPECT_EQ(2, released.load()); };
  bridge->stop();
  EXPECT_EQ(2, released.load());
  hardware.onDestroy = {};
}

TEST_F(BridgeTest, NativeJpegPreservesCaptureThroughSubscriberChanges)
{
  using Jpeg = sensor_msgs::msg::CompressedImage;
  makeBridge(2, true);
  useCalibrationFixture(); // custom mirrored calibration must not leak into the native camera
  ASSERT_TRUE(bridge->start());
  auto *packets = dynamic_cast<libfreenect2::ColorPacketListener *>(hardware.colorListener);
  ASSERT_NE(nullptr, packets);
  auto metadata = subscribe<Info>("hd_native/camera_info");
  auto jpeg = subscribe<Jpeg>("hd_native/image_color/compressed");
  ASSERT_TRUE(waitUntil([&] { fire(bridge->statusTimer()); return hardware.color; }));

  cv::Mat camera(1080, 1920, CV_8UC3, cv::Scalar(2, 10, 80));
  camera.colRange(960, 1920).setTo(cv::Scalar(170, 30, 4));
  std::vector<uint8_t> source;
  ASSERT_TRUE(cv::imencode(".jpg", camera, source));
  // A legal comment is removed by an encoder, even if colors compare equal.
  source.insert(source.begin() + 2, {0xff, 0xfe, 0, 4, 'i', 'd'});
  uint32_t sequence = 0;
  size_t decodes = 0;
  auto capture = [&](bool decode) {
    ++sequence;
    fire(bridge->statusTimer());
    fire(bridge->frameTimer());
    auto wire = source;
    const libfreenect2::ColorPacketView packet{
        wire.data(), wire.size(), sequence * 267u, sequence, 1, 1, 1};
    const bool requested = packets->onColorPacket(packet);
    EXPECT_EQ(decode, requested);
    if(requested)
    {
      ++decodes;
      auto pixels = std::make_unique<TestFrame>(Frame::Color, nullptr);
      pixels->timestamp = packet.timestamp;
      pixels->sequence = packet.sequence;
      cv::Mat sdk(1080, 1920, CV_8UC4, pixels->data);
      cv::cvtColor(cv::imdecode(wire, cv::IMREAD_COLOR), sdk, cv::COLOR_BGR2BGRA);
      deliver(*hardware.colorListener, Frame::Color, std::move(pixels));
    }
    std::fill(wire.begin(), wire.end(), 0); // packet pool is free to overwrite it immediately
    ASSERT_TRUE(bridge->waitPublished(true, sequence));
  };
  auto checkJpeg = [&](const Info &info) {
    Jpeg encoded;
    ASSERT_TRUE(takeSample(jpeg, encoded));
    EXPECT_EQ(info.header, encoded.header);
    EXPECT_EQ("bgr8; jpeg compressed bgr8", encoded.format);
    ASSERT_EQ(source.size(), encoded.data.size());
    EXPECT_EQ(0, std::memcmp(source.data(), encoded.data.data(), source.size()));
  };

  capture(false);
  Info info;
  ASSERT_TRUE(takeSample(metadata, info));
  checkJpeg(info);
  EXPECT_EQ("kinect2_rgb_native_optical_frame", info.header.frame_id);
  EXPECT_EQ(1920u, info.width);
  EXPECT_EQ(1080u, info.height);
  EXPECT_EQ((std::array<double, 9>{1000, 0, 960, 0, 1000, 540, 0, 0, 1}), info.k);
  EXPECT_EQ(std::vector<double>(5, 0.0), info.d);

  auto raw = subscribe<Image>("hd_native/image_color");
  auto legacy = subscribe<Image>("hd/image_color");
  ASSERT_TRUE(waitUntil([&] { return raw->get_publisher_count() && legacy->get_publisher_count(); }));
  capture(true);
  ASSERT_TRUE(takeSample(metadata, info));
  checkJpeg(info);
  Image native, mirrored;
  ASSERT_TRUE(takeSample(raw, native));
  ASSERT_TRUE(takeSample(legacy, mirrored));
  checkLayout(native, 1920, 1080, "bgr8", 3, "kinect2_rgb_native_optical_frame");
  EXPECT_EQ(info.header, native.header);
  EXPECT_EQ(native.header.stamp, mirrored.header.stamp);
  cv::Mat nativePixels(1080, 1920, CV_8UC3, native.data.data());
  cv::Mat mirroredPixels(1080, 1920, CV_8UC3, mirrored.data.data());
  cv::Mat unmirrored;
  cv::flip(mirroredPixels, unmirrored, 1);
  EXPECT_EQ(0, cv::norm(nativePixels, unmirrored, cv::NORM_INF));
  EXPECT_EQ(0, cv::norm(nativePixels, cv::imdecode(source, cv::IMREAD_COLOR), cv::NORM_INF));

  raw.reset();
  capture(true); // a legacy raw reader also shares the native packet's decode
  ASSERT_TRUE(takeSample(legacy, mirrored));
  ASSERT_TRUE(takeSample(metadata, info));
  checkJpeg(info);
  EXPECT_EQ(info.header.stamp, mirrored.header.stamp);

  jpeg.reset();
  legacy.reset();
  raw = subscribe<Image>("hd_native/image_color");
  ASSERT_TRUE(waitUntil([&] { return raw->get_publisher_count() != 0; }));
  capture(true);
  ASSERT_TRUE(takeSample(raw, native));
  ASSERT_TRUE(takeSample(metadata, info));
  EXPECT_EQ(info.header, native.header);
  raw.reset();
  jpeg = subscribe<Jpeg>("hd_native/image_color/compressed");
  ASSERT_TRUE(waitUntil([&] { return jpeg->get_publisher_count() != 0; }));
  capture(false);
  ASSERT_TRUE(takeSample(metadata, info));
  checkJpeg(info);
  jpeg.reset();
  capture(false); // metadata can advance with no JPEG allocation or decoder
  ASSERT_TRUE(takeSample(metadata, info));
  EXPECT_EQ(3u, decodes);
}
#endif

#ifdef TEST_CL_DEPTH_FRAME
class DeviceDepth : public libfreenect2::OpenCLDepthFrame
{
public:
  DeviceDepth(const cl::Buffer &pixels, const cl::Event &produced, std::atomic<int> &released,
              std::atomic<bool> &acquired)
    : pixels(pixels), produced(produced), released(released), acquired(acquired) {}
  ~DeviceDepth() override { ++released; }
  cl_mem buffer() const override { acquired.store(true); return pixels(); }
  cl_event ready() const override { return produced(); }
private:
  cl::Buffer pixels;
  cl::Event produced;
  std::atomic<int> &released;
  std::atomic<bool> &acquired;
};

TEST_F(BridgeTest, WaitsForGpuDepthAndRetainsItsPoolSlotThroughStop)
{
  makeBridge();
  bridge->testPipeline = std::make_unique<libfreenect2::OpenCLPacketPipeline>();
  cl_context sdkContext = nullptr;
  cl_device_id sdkDevice = nullptr;
  if(!libfreenect2::getOpenCLDepthDevice(*bridge->testPipeline, &sdkContext, &sdkDevice))
    GTEST_SKIP() << "SDK OpenCL decoder unavailable";
  node->set_parameter(rclcpp::Parameter("depth_method", "opencl"));
  node->set_parameter(rclcpp::Parameter("reg_method", "opencl"));
  ASSERT_TRUE(bridge->start());
  auto raw = subscribe<Image>("sd/image_depth");
  auto registered = subscribe<Image>("qhd/image_depth_rect");
  ASSERT_TRUE(waitUntil([&] { fire(bridge->statusTimer()); return hardware.depth; }));

  cl::Context context(sdkContext, true);
  cl::Device device(sdkDevice, true);
  cl::CommandQueue producer(context, device);
  std::atomic<int> released{0};
  cv::Mat samples(424, 512, CV_32F, cv::Scalar(1250.5f));
  samples.at<float>(0, 0) = 0;
  samples.at<float>(0, 511) = 1001.5f;
  for(bool cancel : {false, true})
  {
    fire(bridge->frameTimer());
    cl::Buffer pixels(context, CL_MEM_READ_WRITE, samples.total() * samples.elemSize());
    cl::UserEvent gate(context);
    ASSERT_EQ(CL_SUCCESS, producer.enqueueWriteBuffer(pixels, CL_TRUE, 0,
        samples.total() * samples.elemSize(), samples.data));
    std::atomic<bool> acquired{false};
    deliver(*hardware.depthListener, Frame::Ir, std::make_unique<TestFrame>(Frame::Ir, nullptr));
    deliver(*hardware.depthListener, Frame::Depth, std::make_unique<DeviceDepth>(pixels, gate, released, acquired));
    // Always open the gate before any fatal assertion or fixture teardown.
    EXPECT_TRUE(waitUntil([&] { return acquired.load(); }));
    EXPECT_EQ(cancel ? 1 : 0, released.load());
    if(cancel)
    {
      auto closing = std::async(std::launch::async, [&] { bridge->stop(); });
      EXPECT_EQ(std::future_status::timeout, closing.wait_for(30ms));
      EXPECT_EQ(1, released.load());
      EXPECT_EQ(CL_SUCCESS, gate.setStatus(CL_COMPLETE));
      closing.get();
    }
    else
    {
      EXPECT_EQ(CL_SUCCESS, gate.setStatus(CL_COMPLETE));
      Image message, derived;
      ASSERT_TRUE(takeSample(raw, message));
      ASSERT_TRUE(takeSample(registered, derived));
      EXPECT_EQ(message.header.stamp, derived.header.stamp);
      cv::Mat output(424, 512, CV_16UC1, message.data.data());
      EXPECT_EQ(1002, output.at<uint16_t>(0, 0));
      EXPECT_EQ(1250, output.at<uint16_t>(0, 1));
      EXPECT_EQ(0, output.at<uint16_t>(0, 511));
      ASSERT_TRUE(waitUntil([&] { return released == 1; }));
    }
  }
  EXPECT_EQ(2, released.load());
}
#endif

TEST_F(BridgeTest, TransportOnlySubscribersReconnectAndPreserveDepthAndInfrared)
{
  makeBridge();
  ASSERT_TRUE(bridge->start());
  auto reader = std::make_shared<rclcpp::Node>("transport_reader", node->get_namespace());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(reader);
  const uint16_t values[] = {0, 257, 19000, 65535};
  for(const bool infrared : {false, true, false})
  {
    SCOPED_TRACE(infrared ? "IR PNG" : "depth PNG");
    const std::string topic = infrared ? "kinect2/sd/image_ir" : "kinect2/sd/image_depth";
    Image::ConstSharedPtr sample;
    auto sub = image_transport::create_subscription(*reader, topic,
        [&](const Image::ConstSharedPtr &message) { sample = message; },
        infrared ? "compressed" : "compressedDepth", rclcpp::QoS(2), rclcpp::SubscriptionOptions());
    EXPECT_EQ(0u, node->count_subscribers(topic));
    ASSERT_TRUE(waitUntil([&] { fire(bridge->statusTimer()); return hardware.depth; }));
    EXPECT_FALSE(hardware.color);

    auto ir = std::make_unique<TestFrame>(Frame::Ir, nullptr);
    auto depth = std::make_unique<TestFrame>(Frame::Depth, nullptr);
    cv::Mat irPixels(424, 512, CV_32F, ir->data), depthPixels(424, 512, CV_32F, depth->data);
    irPixels.setTo(47);
    depthPixels.setTo(1250);
    auto &input = infrared ? irPixels : depthPixels;
    for(int i = 0; i < 4; ++i)
      input.at<float>(0, 511 - i) = values[i];
    deliver(*hardware.depthListener, Frame::Ir, std::move(ir));
    deliver(*hardware.depthListener, Frame::Depth, std::move(depth));
    ASSERT_TRUE(waitUntil([&] { executor.spin_some(); return static_cast<bool>(sample); }));
    checkLayout(*sample, 512, 424, infrared ? "mono16" : "16UC1", 2, "kinect2_ir_optical_frame");
    ASSERT_GE(sample->data.size(), sizeof(values));
    uint16_t decoded[4];
    std::memcpy(decoded, sample->data.data(), sizeof(decoded));
    for(int i = 0; i < 4; ++i)
      EXPECT_EQ(values[i], decoded[i]) << "pixel " << i;
    sub.shutdown();
    ASSERT_TRUE(waitUntil([&] { fire(bridge->statusTimer()); return !hardware.depth; }));
  }
}

TEST_F(BridgeTest, CompressedRegisteredColorAloneEnablesBothSources)
{
  makeBridge();
  ASSERT_TRUE(bridge->start());
  auto reader = std::make_shared<rclcpp::Node>("registered_color_reader", node->get_namespace());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(reader);
  Image::ConstSharedPtr sample;
  auto sub = image_transport::create_subscription(*reader, "kinect2/sd/image_color_rect",
      [&](const Image::ConstSharedPtr &message) { sample = message; },
      "compressed", rclcpp::QoS(2), rclcpp::SubscriptionOptions());
  EXPECT_EQ(0u, node->count_subscribers("kinect2/sd/image_color_rect"));
  ASSERT_TRUE(waitUntil([&] { fire(bridge->statusTimer()); return hardware.depth && hardware.color; }));
  auto input = std::make_unique<TestFrame>(Frame::Color, nullptr);
  cv::Mat(1080, 1920, CV_8UC4, input->data).setTo(cv::Scalar(20, 100, 180, 0));
  deliver(*hardware.colorListener, Frame::Color, std::move(input));
  ASSERT_TRUE(bridge->waitPublished(true, 1));
  depthPair(hardware);
  ASSERT_TRUE(waitUntil([&] { executor.spin_some(); return static_cast<bool>(sample); }));
  checkLayout(*sample, 512, 424, "bgr8", 3, "kinect2_ir_optical_frame");
  const size_t offset = 200 * sample->step + 200 * 3;
  ASSERT_GE(sample->data.size(), offset + 3);
  EXPECT_NEAR(20, sample->data.data()[offset], 3);
  EXPECT_NEAR(100, sample->data.data()[offset + 1], 3);
  EXPECT_NEAR(180, sample->data.data()[offset + 2], 3);
}

TEST_F(BridgeTest, RectifiedRgbAndMonoSampleTheCalibratedCoordinates)
{
  makeBridge();
  useCalibrationFixture();
  ASSERT_TRUE(bridge->start());
  auto raw = subscribe<Image>("hd/image_color");
  auto rect = subscribe<Image>("hd/image_color_rect");
  auto reader = std::make_shared<rclcpp::Node>("gray_reader", node->get_namespace());
  rclcpp::executors::SingleThreadedExecutor executor;
  executor.add_node(reader);
  Image::ConstSharedPtr gray;
  auto mono = image_transport::create_subscription(*reader, "kinect2/qhd/image_mono_rect",
      [&](const Image::ConstSharedPtr &message) { gray = message; },
      "compressed", rclcpp::QoS(2), rclcpp::SubscriptionOptions());
  ASSERT_TRUE(waitUntil([&] { return mono.getNumPublishers() == 1; }));
  fire(bridge->statusTimer());
  ASSERT_TRUE(hardware.color);
  EXPECT_FALSE(hardware.depth);

  auto input = std::make_unique<TestFrame>(Frame::Color, nullptr);
  cv::Mat pixels(1080, 1920, CV_8UC4, input->data);
  pixels.setTo(cv::Scalar(25, 25, 25, 0));
  // The published raw image is mirrored. Its x=32 lies inside this stripe.
  pixels.colRange(1920 - 42, 1920 - 22).setTo(cv::Scalar(20, 100, 180, 0));
  deliver(*hardware.colorListener, Frame::Color, std::move(input));
  Image rawFrame, rectFrame;
  ASSERT_TRUE(takeSample(raw, rawFrame));
  ASSERT_TRUE(takeSample(rect, rectFrame));
  ASSERT_TRUE(waitUntil([&] { executor.spin_some(); return static_cast<bool>(gray); }));
  checkLayout(rawFrame, 1920, 1080, "bgr8", 3, "kinect2_rgb_optical_frame");
  checkLayout(rectFrame, 1920, 1080, "bgr8", 3, "kinect2_rgb_optical_frame");
  checkLayout(*gray, 960, 540, "mono8", 1, "kinect2_rgb_optical_frame");
  EXPECT_EQ(rawFrame.header, rectFrame.header);
  EXPECT_EQ(rawFrame.header, gray->header);
  const size_t offset = 540 * 1920 * 3 + 160 * 3;
  ASSERT_GE(rawFrame.data.size(), offset + 3);
  ASSERT_GE(rectFrame.data.size(), offset + 3);
  const uint8_t background[] = {25, 25, 25}, stripe[] = {20, 100, 180};
  EXPECT_EQ(0, std::memcmp(background, rawFrame.data.data() + offset, 3));
  EXPECT_EQ(0, std::memcmp(stripe, rectFrame.data.data() + offset, 3));
  ASSERT_GT(gray->data.size(), 270 * 960u + 80);
  EXPECT_NEAR(115, gray->data.data()[270 * 960 + 80], 3);
}

TEST_F(BridgeTest, RegisteredDepthCarriesItsAcquisitionAndColorGeometryWithoutColor)
{
  makeBridge();
  useCalibrationFixture();
  ASSERT_TRUE(bridge->start());
  auto raw = subscribe<Image>("sd/image_depth");
  auto sdInfo = subscribe<Info>("sd/camera_info");
  auto qhd = subscribe<Image>("qhd/image_depth_rect");
  auto qhdInfo = subscribe<Info>("qhd/depth_camera_info");
  auto hd = subscribe<Image>("hd/image_depth_rect");
  auto hdInfo = subscribe<Info>("hd/depth_camera_info");
  fire(bridge->statusTimer());
  ASSERT_TRUE(hardware.depth);
  ASSERT_FALSE(hardware.color);
  depthPair(hardware, 2500);
  Image rawFrame, qhdFrame, hdFrame;
  Info sd, qhdModel, hdModel;
  ASSERT_TRUE(takeSample(raw, rawFrame));
  ASSERT_TRUE(takeSample(qhd, qhdFrame));
  ASSERT_TRUE(takeSample(hd, hdFrame));
  ASSERT_TRUE(takeSample(sdInfo, sd));
  ASSERT_TRUE(takeSample(qhdInfo, qhdModel));
  ASSERT_TRUE(takeSample(hdInfo, hdModel));
  checkLayout(rawFrame, 512, 424, "16UC1", 2, "kinect2_ir_optical_frame");
  checkLayout(qhdFrame, 960, 540, "16UC1", 2, "kinect2_rgb_optical_frame");
  checkLayout(hdFrame, 1920, 1080, "16UC1", 2, "kinect2_rgb_optical_frame");
  EXPECT_EQ(rawFrame.header.stamp, hdFrame.header.stamp);
  EXPECT_EQ(rawFrame.header.stamp, qhdFrame.header.stamp);
  auto checkInfo = [](const Info &info, const Image &image, double fx, double cx, double cy) {
    EXPECT_EQ(image.header, info.header);
    EXPECT_EQ(image.width, info.width);
    EXPECT_EQ(image.height, info.height);
    EXPECT_DOUBLE_EQ(fx, info.k[0]);
    EXPECT_DOUBLE_EQ(cx, info.k[2]);
    EXPECT_DOUBLE_EQ(cy, info.k[5]);
    EXPECT_DOUBLE_EQ(fx, info.p[0]);
    EXPECT_DOUBLE_EQ(cx, info.p[2]);
    EXPECT_DOUBLE_EQ(cy, info.p[6]);
  };
  checkInfo(sd, rawFrame, 365, 256, 212);
  checkInfo(qhdModel, qhdFrame, 500, 480, 270);
  checkInfo(hdModel, hdFrame, 1000, 960, 540);
  for(const auto *registered : {&qhdModel, &hdModel})
  {
    EXPECT_EQ("plumb_bob", registered->distortion_model);
    EXPECT_EQ(std::vector<double>(5, 0.0), registered->d);
  }
}

TEST_F(BridgeTest, ViridisCompanionsShareDepthGeometryAndFollowIndependentDemand)
{
  const std::vector<std::string> views{
      "sd/image_depth", "sd/image_depth_rect", "qhd/image_depth_rect", "hd/image_depth_rect"};
  makeBridge();
  ASSERT_TRUE(bridge->start());
  for(const auto &view : views)
    EXPECT_EQ(0u, node->count_publishers("kinect2/" + view + "_viridis"));
  bridge.reset();

  makeBridge(1, false, true);
  useCalibrationFixture();
  ASSERT_TRUE(bridge->start());
  fire(bridge->statusTimer());
  ASSERT_FALSE(hardware.depth);
  std::vector<rclcpp::Subscription<Image>::SharedPtr> previews;
  for(const auto &view : views)
  {
    ASSERT_EQ(1u, node->count_publishers("kinect2/" + view + "_viridis"));
    previews.push_back(subscribe<Image>(view + "_viridis"));
  }
  fire(bridge->statusTimer());
  ASSERT_TRUE(hardware.depth);
  ASSERT_FALSE(hardware.color);
  depthPair(hardware, 2250);
  for(const auto &preview : previews)
  {
    Image image;
    ASSERT_TRUE(takeSample(preview, image));
    EXPECT_EQ("rgb8", image.encoding);
  }

  std::vector<rclcpp::Subscription<Image>::SharedPtr> depths;
  for(const auto &view : views)
    depths.push_back(subscribe<Image>(view));
  fire(bridge->statusTimer());
  fire(bridge->frameTimer());
  auto input = std::make_unique<TestFrame>(Frame::Depth, nullptr);
  cv::Mat pixels(424, 512, CV_32F, input->data);
  for(int x = 0; x < pixels.cols; ++x)
    pixels.col(x).setTo(12 * x);
  deliver(*hardware.depthListener, Frame::Ir, std::make_unique<TestFrame>(Frame::Ir, nullptr));
  deliver(*hardware.depthListener, Frame::Depth, std::move(input));

  for(size_t i = 0; i < views.size(); ++i)
  {
    SCOPED_TRACE(views[i]);
    Image numeric, rgb;
    ASSERT_TRUE(takeSample(depths[i], numeric));
    ASSERT_TRUE(takeSample(previews[i], rgb));
    ASSERT_EQ("16UC1", numeric.encoding);
    EXPECT_EQ(numeric.header, rgb.header);
    checkLayout(rgb, numeric.width, numeric.height, "rgb8", 3, numeric.header.frame_id.c_str());
    cv::Mat millimetres(numeric.height, numeric.width, CV_16U, numeric.data.data());
    cv::Mat gray, expected;
    cv::convertScaleAbs(millimetres, gray, 255.0 / 4500);
    cv::applyColorMap(gray, expected, cv::COLORMAP_VIRIDIS);
    cv::cvtColor(expected, expected, cv::COLOR_BGR2RGB);
    expected.setTo(cv::Scalar::all(0), gray == 0);
    EXPECT_EQ(0, cv::norm(expected, cv::Mat(expected.size(), CV_8UC3, rgb.data.data()), cv::NORM_INF));
  }
  previews.clear();
  depths.clear();
  fire(bridge->statusTimer());
  EXPECT_FALSE(hardware.depth);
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
