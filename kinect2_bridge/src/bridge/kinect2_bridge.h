/*
 * Copyright (C) 2025 Garrett Brown
 * This file is part of OASIS Kinect2 - https://github.com/eigendude/oasis_kinect2
 *
 * Copyright (C) 2014 University of Bremen, Institute for Artificial Intelligence
 * This file is derived from IAI Kinect2 - https://github.com/code-iai/iai_kinect2
 *
 * SPDX-License-Identifier: Apache-2.0
 * See the file LICENSE for more information.
 */
#pragma once

#include "native_color.h"

#include <image_transport/publisher.hpp>
#include <libfreenect2/frame_listener_impl.h>
#include <libfreenect2/libfreenect2.hpp>
#include <libfreenect2/packet_pipeline.h>
#include <libfreenect2/registration.h>
#include <opencv2/core/mat.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/timer.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/image.hpp>

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

namespace rclcpp
{
class Node;
}

class DepthRegistration;

class Kinect2Bridge
{
public:
  Kinect2Bridge(rclcpp::Node& node);

  virtual ~Kinect2Bridge();

  bool start();
  bool hasFailed() const;
  void stop();

private:
  friend class Kinect2BridgeTestDriver;

  enum Image
  {
    IR_SD = 0,
    IR_SD_RECT,

    DEPTH_SD,
    DEPTH_SD_RECT,
    DEPTH_HD,
    DEPTH_QHD,

    VIRIDIS_SD,
    VIRIDIS_SD_RECT,
    VIRIDIS_HD,
    VIRIDIS_QHD,

    COLOR_SD_RECT,
    COLOR_HD,
    COLOR_HD_RECT,
    COLOR_QHD,
    COLOR_QHD_RECT,

    MONO_HD,
    MONO_HD_RECT,
    MONO_QHD,
    MONO_QHD_RECT,

    COUNT
  };

  static constexpr Image viridisView(Image depth)
  {
    return static_cast<Image>(VIRIDIS_SD + (depth - DEPTH_SD));
  }
  static bool needsDepth(const std::vector<bool> &status, Image depth)
  {
    return status[depth] || status[viridisView(depth)];
  }

  using ImageMessages = std::vector<sensor_msgs::msg::Image::UniquePtr>;

  enum class Session { New, Running, Stopped, Failed };

  // The executor can retain a dispatched timer after cancellation. It captures
  // this gate by value and may dereference the bridge only while holding it.
  // Start, device reconfiguration and cleanup also run under this mutex.
  struct TimerCallbacks
  {
    std::mutex mutex;
    Kinect2Bridge *bridge = nullptr;
  };

  struct Stream : libfreenect2::FrameListener
  {
    // The SDK can finish decoding after USB stops. Keep its callback target
    // alive while releasing queued frames before their pipeline's pools.
    bool onNewFrame(libfreenect2::Frame::Type type, libfreenect2::Frame *frame) override
    {
      std::lock_guard lock(inputMutex);
      return listener && listener->onNewFrame(type, frame);
    }
    void stopInput()
    {
      std::lock_guard lock(inputMutex);
      listener.reset();
    }

    std::mutex inputMutex;
    std::unique_ptr<libfreenect2::SyncMultiFrameListener> listener;
    std::mutex acquisition;
    size_t received = 0;  // acquisition
    bool enabled = false; // stateMutex, as are pending, published and status
    bool pending = false;
    size_t published = 0;
  };

#ifdef KINECT_IMAGE_OPENCL
  struct GpuState;
  struct GpuFrame;
  std::unique_ptr<GpuState> gpu;
  void acquireGpu(libfreenect2::FrameMap &frames, bool isColor,
                  const std::vector<bool> &requested, GpuFrame &input, NativeColorSample &native);
  void processGpu(const GpuFrame &input, bool isColor, std::vector<bool> &requested,
                  std::vector<cv::Mat> &images, NativeColorSample &native, ImageMessages &messages);
#endif
  void processRegisteredDepth(const cv::Mat &mirrored, const std::vector<bool> &requested,
                                 std::vector<cv::Mat> &images);
  void cleanup();
  void requestStop(bool failure);
  void fail(const char *reason);
  void startTimers();
  virtual std::thread startWorker(size_t id);
  virtual std::unique_ptr<libfreenect2::Freenect2Device> openDevice(
      std::string &sensor, const std::string &method, int32_t depthDevice);
  bool initialize();
  bool initRegistration(const std::string &method, const int32_t device, const double maxDepth);
  std::unique_ptr<libfreenect2::PacketPipeline> createPipeline(const std::string &method, const int32_t device);
  void initConfig(const bool bilateral_filter, const bool edge_aware_filter, const double minDepth, const double maxDepth);
  void initTopics(const int32_t queueSize, const std::string &base_name);
  std::string configureTransport(const std::string &topic, Image type);
  bool initDevice(const std::string &sensor);
  void initCalibration(const std::string &calib_path, const std::string &sensor);
  bool loadCalibrationFile(const std::string &filename, cv::Mat &cameraMatrix, cv::Mat &distortion) const;
  bool loadCalibrationPoseFile(const std::string &filename, cv::Mat &rotation, cv::Mat &translation) const;
  bool loadCalibrationDepthFile(const std::string &filename, std::chrono::nanoseconds &depthShift) const;
  void createCameraInfo();
  void createCameraInfo(const cv::Size &size, const cv::Mat &cameraMatrix, const cv::Mat &distortion, const cv::Mat &rotation, const cv::Mat &projection, sensor_msgs::msg::CameraInfo &cameraInfo) const;
  void callbackStatus();
  void updateStatus(bool &isSubscribedColor, bool &isSubscribedDepth);
  void main();
  void threadDispatcher(const size_t id);
  bool receive(Stream &stream);
  void copyIrDepth(const libfreenect2::FrameMap &frames, cv::Mat &depth, std::vector<cv::Mat> &images, const std::vector<bool> &status);
  void copyColor(const libfreenect2::FrameMap &frames, std::vector<cv::Mat> &images, const std::vector<bool> &status);
  libfreenect2::Frame::Format registerColor(const cv::Mat &depth, libfreenect2::Frame &registered);
  void processIrDepth(const cv::Mat &depth, std::vector<cv::Mat> &images, std::vector<bool> &status);
  void processColor(std::vector<cv::Mat> &images, const std::vector<bool> &status);
  void publishImages(const std::vector<cv::Mat> &images, const std_msgs::msg::Header &header, const std::vector<bool> &status, const size_t frame, Stream &stream, const size_t begin, const size_t end, NativeColorSample native, ImageMessages messages);
  static const char *imageEncoding(Image type);
  static cv::Mat prepareImage(Image type, cv::Size size, sensor_msgs::msg::Image::UniquePtr &message);
  void finishImage(const cv::Mat &pixels, const std_msgs::msg::Header &header, Image type,
                   sensor_msgs::msg::Image::UniquePtr &message) const;
  void publishStaticTF();
  static void setThreadName(const std::string &name);

  // Construction parameters
  rclcpp::Node& node;

  // Main loop state
  std::chrono::steady_clock::time_point nextFrame{};

  std::string baseNameTF;

  cv::Size sizeColor;
  cv::Size sizeIr;
  cv::Size sizeLowRes;
  libfreenect2::Frame color;
  cv::Mat cameraMatrixColor;
  cv::Mat distortionColor;
  cv::Mat cameraMatrixLowRes;
  cv::Mat cameraMatrixIr;
  cv::Mat distortionIr;
  cv::Mat cameraMatrixDepth;
  cv::Mat distortionDepth;
  cv::Mat rotation;
  cv::Mat translation;
  cv::Mat map1Color;
  cv::Mat map2Color;
  cv::Mat map1Ir;
  cv::Mat map2Ir;
  cv::Mat map1LowRes;
  cv::Mat map2LowRes;

  // Workers never take the callback gate. Acquisition may nest stateMutex
  // or a registration mutex; neither nests acquisition. Cleanup joins with
  // only the gate held. Publishers and listeners outlive all workers.
  std::shared_ptr<TimerCallbacks> callbacks = std::make_shared<TimerCallbacks>();
  std::atomic<Session> session{Session::New};
  std::mutex stateMutex;
  std::condition_variable publicationChanged;
  std::mutex lockRegLowRes;
  std::mutex lockRegHighRes;
  std::mutex lockRegSD;
  std::vector<std::thread> threads;
  bool publishTF = false;
  std::thread tfPublisher;

  libfreenect2::Freenect2 freenect2;
  Stream colorStream, depthStream;
#ifdef KINECT_NATIVE_JPEG
  std::unique_ptr<NativeColor> nativeColor;
#endif
  std::unique_ptr<libfreenect2::Freenect2Device> device;
  libfreenect2::PacketPipeline *packetPipeline = nullptr; // borrowed until device destruction
  bool deviceActive = false; // callback gate
  std::unique_ptr<libfreenect2::Registration> registration;
  libfreenect2::Freenect2Device::ColorCameraParams colorParams;
  libfreenect2::Freenect2Device::IrCameraParams irParams;
  std::unique_ptr<DepthRegistration> depthRegLowRes, depthRegHighRes;

  std::chrono::nanoseconds deltaT{}, depthShift{};

  std::vector<image_transport::Publisher> imagePubs;
  std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::CameraInfo>> infoHDPub;
  std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::CameraInfo>> infoQHDPub;
  std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::CameraInfo>> infoIRPub;
  std::shared_ptr<rclcpp::Publisher<sensor_msgs::msg::CameraInfo>> infoHDDepthPub, infoQHDDepthPub;
  std::shared_ptr<rclcpp::TimerBase> checkTimer;
  std::shared_ptr<rclcpp::TimerBase> mainTimer;
  sensor_msgs::msg::CameraInfo infoHD, infoQHD, infoIR;
  std::vector<bool> status;
};
