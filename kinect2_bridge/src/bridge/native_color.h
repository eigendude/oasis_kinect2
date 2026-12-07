// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>

struct NativeColorSample
{
  sensor_msgs::msg::CompressedImage::SharedPtr jpeg;
  sensor_msgs::msg::Image::SharedPtr raw;
};

#if __has_include(                                                                                 \
    <libfreenect2/color_packet_listener.hpp>) && __has_include(<image_transport/jpeg_source.hpp>)
#define KINECT_NATIVE_JPEG 1
#include <image_transport/publisher.hpp>
#include <libfreenect2/color_packet_listener.hpp>
#include <libfreenect2/libfreenect2.hpp>
#include <rclcpp/node.hpp>
#include <sensor_msgs/msg/camera_info.hpp>

#include <atomic>
#include <memory>
#include <string>

// The SDK serializes packet and decoded callbacks on its RGB worker. It can reuse
// the packet immediately after onColorPacket returns, even before ROS acquisition.
class NativeColor : public libfreenect2::FrameListener, public libfreenect2::ColorPacketListener
{
public:
  NativeColor(rclcpp::Node &node, FrameListener &target);
  ~NativeColor() override;
  void advertise(const std::string &topic, const rclcpp::QoS &qos, std::string formatParameter,
                 const std::string &opticalFrame,
                 const libfreenect2::Freenect2Device::ColorCameraParams &camera);
  bool updateDemand(bool legacyPixels, bool legacyInfo);
  bool onColorPacket(const libfreenect2::ColorPacketView &packet) override;
  bool onNewFrame(libfreenect2::Frame::Type type, libfreenect2::Frame *frame) override;
  static libfreenect2::Frame &source(libfreenect2::Frame &frame);
  static bool acquire(libfreenect2::Frame &frame, NativeColorSample &sample);
  void publish(NativeColorSample &sample, std_msgs::msg::Header header);

private:
  struct Capture;
  enum Demand : unsigned
  {
    CaptureInfo = 1,
    Decode = 2,
    Jpeg = 4,
    NativePixels = 8
  };
  rclcpp::Node &node;
  FrameListener &target;
  image_transport::Publisher publisher;
  rclcpp::Publisher<sensor_msgs::msg::CameraInfo>::SharedPtr infoPublisher;
  sensor_msgs::msg::CameraInfo info;
  std::string formatParameter;
  std::atomic<unsigned> demand{0};
  std::atomic<bool> expectedRaw{false}, transportRequestedPixels{false};
  std::unique_ptr<Capture> pending; // SDK RGB worker only
};
#endif
