// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0

#include "native_color.h"

#ifdef KINECT_NATIVE_JPEG
#include <image_transport/camera_common.hpp>
#include <image_transport/image_transport.hpp>
#include <opencv2/imgproc.hpp>

#include <cmath>
#include <stdexcept>

using libfreenect2::Frame;

// A SyncMultiFrameListener may replace an unconsumed capture. Keeping both
// representations in its one queue entry prevents pairing across replacement.
struct NativeColor::Capture : Frame
{
  Capture(const libfreenect2::ColorPacketView &packet, unsigned requested)
      : Frame(0, 0, 0), nativePixels(requested & NativePixels)
  {
    timestamp = packet.timestamp;
    sequence = packet.sequence;
    exposure = packet.exposure;
    gain = packet.gain;
    gamma = packet.gamma;
    if (requested & Jpeg)
    {
      jpeg = std::make_shared<sensor_msgs::msg::CompressedImage>();
      jpeg->format = "bgr8; jpeg compressed bgr8";
      jpeg->data.assign(packet.data, packet.data + packet.size);
    }
  }

  void attach(Frame *frame)
  {
    owner.reset(frame);
    width = frame->width;
    height = frame->height;
    bytes_per_pixel = frame->bytes_per_pixel;
    data = frame->data;
    format = frame->format;
    status = frame->status;
  }

  bool nativePixels;
  std::unique_ptr<Frame> owner;
  sensor_msgs::msg::CompressedImage::SharedPtr jpeg;
};

NativeColor::NativeColor(rclcpp::Node &node, FrameListener &target) : node(node), target(target) {}
NativeColor::~NativeColor() = default;

void NativeColor::advertise(const std::string &topic, const rclcpp::QoS &qos, std::string format,
                            const std::string &opticalFrame,
                            const libfreenect2::Freenect2Device::ColorCameraParams &camera)
{
  publisher = image_transport::create_publisher(node, topic, qos);
  infoPublisher = node.create_publisher<sensor_msgs::msg::CameraInfo>(
      image_transport::getCameraInfoTopic(publisher.getTopic()), qos);
  formatParameter = std::move(format);
  // The SDK registration samples its unflipped RGB buffer using these factory
  // parameters. The SDK supplies no color-distortion coefficients.
  if (!std::isfinite(camera.fx) || !std::isfinite(camera.fy) ||
      !(camera.fx > 0 && camera.fy > 0 && camera.cx >= 0 && camera.cx < 1920 && camera.cy >= 0 &&
        camera.cy < 1080))
    throw std::invalid_argument("Missing factory intrinsics for the sensor-native RGB image");
  info.header.frame_id = opticalFrame;
  info.width = 1920;
  info.height = 1080;
  info.distortion_model = "plumb_bob";
  info.d.assign(5, 0.0);
  info.k = {camera.fx, 0, camera.cx, 0, camera.fy, camera.cy, 0, 0, 1};
  info.r = {1, 0, 0, 0, 1, 0, 0, 0, 1};
  info.p = {camera.fx, 0, camera.cx, 0, 0, camera.fy, camera.cy, 0, 0, 0, 1, 0};
}

bool NativeColor::updateDemand(bool legacyPixels, bool legacyInfo)
{
  const bool images = publisher.getNumSubscribers() != 0;
  const bool metadata = infoPublisher->get_subscription_count() != 0;
  const auto topic = publisher.getTopic();
  const bool compressed =
      images && !formatParameter.empty() &&
      node.count_subscribers(
          node.get_node_topics_interface()->resolve_topic_name(topic + "/compressed")) != 0;
  const bool jpeg = compressed && node.get_parameter(formatParameter).as_string() == "jpeg";
  // The timer snapshots subscriptions for acquisition. The actual publisher
  // can also request raw when a plugin lacks passthrough, or changes format.
  const bool requestedRaw = images && (node.count_subscribers(topic) != 0 || (compressed && !jpeg));
  expectedRaw.store(requestedRaw);
  const bool raw = requestedRaw || (images && transportRequestedPixels.load());
  demand.store((jpeg ? Jpeg : 0u) | (raw ? NativePixels : 0u) |
               (legacyPixels || raw ? Decode : 0u) | (metadata || legacyInfo ? CaptureInfo : 0u));
  return images || metadata;
}

bool NativeColor::onColorPacket(const libfreenect2::ColorPacketView &packet)
{
  pending.reset(); // A failed decoder need not have delivered a frame.
  const unsigned requested = demand.load();
  if (requested == 0 || requested == Decode)
    return requested == Decode;
  try
  {
    pending = std::make_unique<Capture>(packet, requested);
    if (requested & Decode)
      return true;
    if (target.onNewFrame(Frame::Color, pending.get()))
      pending.release();
    else
      pending.reset();
    return false;
  }
  catch (const std::exception &error)
  {
    RCLCPP_ERROR(node.get_logger(), "Dropped native color packet: %s", error.what());
    pending.reset();
    return false;
  }
}

bool NativeColor::onNewFrame(Frame::Type type, Frame *frame)
{
  auto capture = std::move(pending);
  if (!capture || capture->sequence != frame->sequence || capture->timestamp != frame->timestamp)
    return target.onNewFrame(type, frame);
  capture->attach(frame);
  try
  {
    if (target.onNewFrame(type, capture.get()))
    {
      capture.release();
      return true;
    }
  }
  catch (const std::exception &error)
  {
    RCLCPP_ERROR(node.get_logger(), "Dropped decoded color frame: %s", error.what());
  }
  capture->owner.release(); // the SDK retains a rejected frame
  return false;
}

Frame &NativeColor::source(Frame &frame)
{
  auto *capture = dynamic_cast<Capture *>(&frame);
  return capture && capture->owner ? *capture->owner : frame;
}

bool NativeColor::acquire(Frame &frame, NativeColorSample &sample)
{
  auto *capture = dynamic_cast<Capture *>(&frame);
  if (!capture)
    return true;
  sample.jpeg = std::move(capture->jpeg);
  if (!capture->owner)
    return false;
  if (capture->nativePixels && frame.status == 0 && frame.width == 1920 &&
      frame.height == 1080 && frame.bytes_per_pixel == 4 &&
      (frame.format == Frame::BGRX || frame.format == Frame::RGBX))
  {
    sample.raw = std::make_shared<sensor_msgs::msg::Image>();
    auto &raw = *sample.raw;
    raw.width = frame.width;
    raw.height = frame.height;
    raw.encoding = "bgr8";
    raw.step = 3 * raw.width;
    raw.data.resize(raw.step * raw.height);
    // GPU-backed frames fill this same message from the final packing kernel.
    if (!frame.data)
      return true;
    cv::Mat output(raw.height, raw.width, CV_8UC3, raw.data.data());
    cv::cvtColor(cv::Mat(raw.height, raw.width, CV_8UC4, frame.data), output,
                 frame.format == Frame::BGRX ? cv::COLOR_BGRA2BGR : cv::COLOR_RGBA2BGR);
  }
  return true;
}

void NativeColor::publish(NativeColorSample &sample, std_msgs::msg::Header header)
{
  header.frame_id = info.header.frame_id;
  if (sample.jpeg)
    sample.jpeg->header = header;
  if (sample.raw)
    sample.raw->header = header;
  bool requestedRaw = false;
  publisher.publish([&] { return sample.jpeg; },
                    [&]
                    {
                      requestedRaw = true;
                      return sample.raw;
                    });
  transportRequestedPixels.store(requestedRaw && !expectedRaw.load());
  if (infoPublisher->get_subscription_count())
  {
    auto calibrated = info;
    calibrated.header = header;
    infoPublisher->publish(calibrated);
  }
}
#endif
