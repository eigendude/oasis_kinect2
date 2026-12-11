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

#include "kinect2_bridge.h"

#include "depth_viridis.h"
#include "kinect2_bridge/kinect2_definitions.h"
#ifdef KINECT_IMAGE_OPENCL
#include "color_registration_opencl.h"
#include "image_transforms_opencl.h"
#include "opencl_checks.h"
#if __has_include(<kinect2_registration/opencl_input.h>)
#include <kinect2_registration/opencl_input.h>
#define KINECT_CL_REGISTRATION_INPUT 1
#endif
#if defined(LIBFREENECT2_WITH_OPENCL_SUPPORT) && __has_include(<libfreenect2/opencl_depth_frame.hpp>)
#include <libfreenect2/opencl_depth_frame.hpp>
#define KINECT_CL_DEPTH_FRAMES 1
#endif
#ifdef KINECT_VA_SHARING
#include "va_color_opencl.h"
#endif
#endif

#include <cv_bridge/cv_bridge.hpp>
#include <image_transport/image_transport.hpp>
#include <kinect2_registration/kinect2_console.h>
#include <kinect2_registration/kinect2_registration.h>
#include <libfreenect2/config.h>
#include <opencv2/opencv.hpp>
#include <rcl_interfaces/msg/parameter_descriptor.hpp>
#include <rclcpp/create_timer.hpp>
#include <rclcpp/node.hpp>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/time.hpp>
#include <sensor_msgs/image_encodings.hpp>
#include <std_msgs/msg/header.hpp>
//#include <tf/transform_broadcaster.h> // TODO: tf2

#include <algorithm>
#include <iostream>
#include <limits>
#include <sstream>
#include <stdexcept>
#include <stdio.h>
#include <stdlib.h>
#include <sys/stat.h>
#include <unistd.h>

#if defined(__linux__)
#include <sys/prctl.h>
#elif defined(__APPLE__)
#include <pthread.h>
#endif

using namespace std::chrono_literals;

namespace
{
using libfreenect2::Frame;

// The listener owns queued frames; the sole reader owns each dequeued map
// until release, including when validation or an OpenCV operation throws.
struct AcquiredFrames
{
  libfreenect2::SyncMultiFrameListener &listener;
  libfreenect2::FrameMap frames;

  ~AcquiredFrames()
  {
    if(!frames.empty())
      listener.release(frames);
  }
};

const Frame &checkedFrame(const libfreenect2::FrameMap &frames, Frame::Type type, const cv::Size &size,
                          bool onDevice = false)
{
  const auto *frame = frames.at(type);
  if(!frame || frame->status != 0)
    throw std::runtime_error(type == Frame::Color ? "RGB packet processor failure" : "IR/depth packet processor failure");
  const bool validFormat = type == Frame::Color ? frame->format == Frame::BGRX || frame->format == Frame::RGBX
                                                 : frame->format == Frame::Float;
  if(!validFormat || (!frame->data && !onDevice) || frame->bytes_per_pixel != 4 ||
     frame->width != static_cast<size_t>(size.width) || frame->height != static_cast<size_t>(size.height))
    throw std::runtime_error("Invalid Kinect frame format or dimensions");
  return *frame;
}

// Called under the backend's registration lock. Both backends return
// frame-owned pixels on success; reject incomplete results before encoding.
void registerDepth(DepthRegistration &backend, rclcpp::Logger logger, const cv::Mat &depth,
                   const cv::Size &size, cv::Mat &output)
{
  if(!backend.registerDepth(logger, depth, output) || output.empty() || output.size() != size ||
     output.type() != CV_16UC1)
    throw std::runtime_error("Depth registration failed for " + std::to_string(size.width) +
                             "x" + std::to_string(size.height));
}
}

#ifdef KINECT_IMAGE_OPENCL
struct Kinect2Bridge::GpuFrame
{
  std::unique_ptr<Frame> irOwner, depthOwner;
  cl::Buffer color, ir, depth;
  bool rgbx = false;
  bool packNative = false;
};

struct Kinect2Bridge::GpuState
{
  static cl::Context decoderContext(Kinect2Bridge &bridge, const cl::Device &device)
  {
#ifdef KINECT_CL_DEPTH_FRAMES
    cl_context context = nullptr;
    cl_device_id selected = nullptr;
    if(bridge.packetPipeline &&
       libfreenect2::getOpenCLDepthDevice(*bridge.packetPipeline, &context, &selected) &&
       context && selected == device())
      return cl::Context(context, true);
#endif
    return {};
  }
  cl::Context sdkContext;
#ifdef KINECT_VA_COLOR
  static std::unique_ptr<VaColorOpenCL> matchColor(Kinect2Bridge &bridge, const cl::Device &device, const cl::Context &context)
  {
    if(!bridge.packetPipeline)
      return {};
    const auto display = libfreenect2::getVaapiDisplay(*bridge.packetPipeline);
    if(!display)
      return {};
    try
    {
      return std::make_unique<VaColorOpenCL>(display, device, clGetExtensionFunctionAddressForPlatform, context);
    }
    catch(const std::exception &error)
    {
      RCLCPP_WARN(bridge.node.get_logger(), "Kinect VA sharing unavailable: %s", error.what());
      return {};
    }
  }
  std::unique_ptr<VaColorOpenCL> vaColor;
#endif
  GpuState(Kinect2Bridge &bridge, int deviceIndex)
    : GpuState(bridge, ImageTransformsOpenCL::selectGpu(deviceIndex)) {}

  GpuState(Kinect2Bridge &bridge, const cl::Device &device)
    : sdkContext(decoderContext(bridge, device)),
#ifdef KINECT_VA_COLOR
      vaColor(matchColor(bridge, device, sdkContext)),
      transforms(device, vaColor ? vaColor->context() : sdkContext,
#else
      transforms(device, sdkContext,
#endif
                 bridge.map1Color, bridge.map2Color, bridge.map1LowRes,
                 bridge.map2LowRes, bridge.map1Ir, bridge.map2Ir),
      registration(transforms.context(), transforms.device(), *bridge.registration,
                   bridge.irParams, bridge.colorParams),
      colorQueue(transforms.makeQueue()), depthQueue(transforms.makeQueue())
  {
#ifdef KINECT_VA_COLOR
    if(vaColor && !libfreenect2::setVaapiSurfaceOutput(*bridge.packetPipeline, true))
    {
      vaColor.reset();
      RCLCPP_WARN(bridge.node.get_logger(), "Kinect VA surfaces unavailable; using host BGRX");
    }
#endif
  }

#ifdef KINECT_CL_REGISTRATION_INPUT
  OpenCLRegistrationInput *regLow = nullptr, *regHigh = nullptr;
#endif
  ImageTransformsOpenCL transforms;
  ColorRegistrationOpenCL registration;
  cl::CommandQueue colorQueue, depthQueue;
  cl::Buffer cachedColor; // lockRegSD, paired with color.format
  std::atomic<bool> loggedSurface{false}, loggedSurfaceFallback{false};
  std::atomic<bool> loggedColor{false}, loggedScalar{false}, loggedRegisteredColor{false};
};
#endif

Kinect2Bridge::Kinect2Bridge(rclcpp::Node& node)
  : node(node), sizeColor(1920, 1080), sizeIr(512, 424), sizeLowRes(sizeColor.width / 2, sizeColor.height / 2),
    color(sizeColor.width, sizeColor.height, 4)
{
  // Initialize member variables
  status.resize(COUNT, false);

  // Declare ROS parameters
  this->node.declare_parameter<std::string>("base_name", K2_DEFAULT_NS);
  this->node.declare_parameter<std::string>("sensor", "");
  this->node.declare_parameter<double>("fps_limit", -1.0);
  this->node.declare_parameter<std::string>("calib_path", K2_CALIB_PATH);
  if(node.get_node_parameters_interface()->get_parameter_overrides().count("use_png"))
    RCLCPP_WARN(node.get_logger(), "use_png is retired. IR uses PNG and depth uses compressedDepth.");
  this->node.declare_parameter<int>("jpeg_quality", 90);
  this->node.declare_parameter<int>("png_level", 1);
  this->node.declare_parameter<std::string>("depth_method", "cpu");
  this->node.declare_parameter<int>("depth_device", -1);
  this->node.declare_parameter<std::string>("reg_method", "default");
  this->node.declare_parameter<int>("reg_device", -1);
  this->node.declare_parameter<double>("max_depth", 12.0);
  this->node.declare_parameter<double>("min_depth", 0.1);
  this->node.declare_parameter<int>("queue_size", 2);
  this->node.declare_parameter<bool>("bilateral_filter", true);
  this->node.declare_parameter<bool>("edge_aware_filter", true);
  rcl_interfaces::msg::ParameterDescriptor startup;
  startup.read_only = true;
  this->node.declare_parameter<bool>("publish_native_color", false, startup);
  this->node.declare_parameter<bool>("publish_viridis", false, startup);
  this->node.declare_parameter<bool>("publish_tf", false);
  this->node.declare_parameter<std::string>("base_name_tf", K2_DEFAULT_NS);
  this->node.declare_parameter<int>("worker_threads", 4);
}

Kinect2Bridge::~Kinect2Bridge()
{
  stop();
}

bool Kinect2Bridge::hasFailed() const
{
  return session == Session::Failed;
}

bool Kinect2Bridge::start()
{
  std::lock_guard gate(callbacks->mutex);
  if(session != Session::New)
  {
    OUT_ERROR(node.get_logger(), "A Kinect2Bridge can only be started once");
    return false;
  }

  try
  {
    if(!initialize())
      throw std::runtime_error("Kinect initialization failed");

    nextFrame = std::chrono::steady_clock::now() + std::chrono::duration_cast<std::chrono::seconds>(deltaT);
    session = Session::Running;
    callbacks->bridge = this;
    startTimers();
    if(publishTF)
      tfPublisher = std::thread(&Kinect2Bridge::publishStaticTF, this);
    for(size_t i = 0; i < threads.size(); ++i)
      threads[i] = startWorker(i);
    return true;
  }
  catch(const std::exception &error)
  {
    fail(error.what());
  }
  catch(...)
  {
    fail("Unknown Kinect startup failure");
  }
  cleanup();
  return false;
}

std::thread Kinect2Bridge::startWorker(size_t id)
{
  return std::thread(&Kinect2Bridge::threadDispatcher, this, id);
}

void Kinect2Bridge::requestStop(bool failure)
{
  {
    std::lock_guard lock(stateMutex);
    if(session != Session::Failed)
      session = failure ? Session::Failed : Session::Stopped;
  }
  publicationChanged.notify_all();
}

void Kinect2Bridge::fail(const char *reason)
{
  requestStop(true);
  OUT_ERROR(node.get_logger(), reason);
}

void Kinect2Bridge::stop()
{
  std::lock_guard gate(callbacks->mutex);
  cleanup();
}

void Kinect2Bridge::cleanup()
{
  callbacks->bridge = nullptr;
  requestStop(false);
  auto cancelTimer = [this](rclcpp::TimerBase::SharedPtr &timer) {
    if(!timer)
      return;
    try
    {
      timer->cancel();
    }
    catch(const std::exception &error)
    {
      fail(error.what());
    }
    timer.reset();
  };
  cancelTimer(checkTimer);
  cancelTimer(mainTimer);

  for(auto &thread : threads)
  {
    if(thread.joinable())
      thread.join();
  }
  threads.clear();
  if(tfPublisher.joinable())
    tfPublisher.join();

  // No bridge reader remains. Discard even an incomplete IR/depth set
  // before the SDK destroys the allocator those frames return to.
  colorStream.stopInput();
  depthStream.stopInput();
#ifdef KINECT_IMAGE_OPENCL
  // No worker or queued SDK frame remains. Release a VA-sharing context
  // while its decoder-owned VADisplay is still valid.
  gpu.reset();
#endif
  depthRegLowRes.reset();
  depthRegHighRes.reset();
  if(device)
  {
    try
    {
      if(deviceActive && !device->stop())
        fail("Could not stop Kinect device");
      if(!device->close())
        fail("Could not close Kinect device");
    }
    catch(const std::exception &error)
    {
      fail(error.what());
    }
    catch(...)
    {
      fail("Unknown Kinect device shutdown failure");
    }
    deviceActive = false;
    // The SDK destructor unregisters the device and destroys its pipeline.
    // Its callbacks can still reach the disconnected Stream objects.
    device.reset();
    packetPipeline = nullptr;
  }
#ifdef KINECT_NATIVE_JPEG
  nativeColor.reset();
#endif
  registration.reset();
  imagePubs.clear();
  infoHDDepthPub.reset();
  infoQHDDepthPub.reset();
  infoHDPub.reset();
  infoQHDPub.reset();
  infoIRPub.reset();
}

bool Kinect2Bridge::initialize()
{
  double fps_limit, maxDepth, minDepth;
  bool bilateral_filter, edge_aware_filter;
  int32_t jpeg_quality, png_level, queueSize, reg_dev, depth_dev, worker_threads;
  std::string depth_method, reg_method, calib_path, sensor, base_name;

  std::string depthDefault = "cpu";
  std::string regDefault = "default";

#ifdef LIBFREENECT2_WITH_OPENGL_SUPPORT
  depthDefault = "opengl";
#endif
#ifdef LIBFREENECT2_WITH_OPENCL_SUPPORT
  depthDefault = "opencl";
#endif
#ifdef LIBFREENECT2_WITH_CUDA_SUPPORT
  depthDefault = "cuda";
#endif
#ifdef DEPTH_REG_OPENCL
  regDefault = "opencl";
#endif

  node.get_parameter_or("base_name", base_name, std::string(K2_DEFAULT_NS));
  node.get_parameter_or("sensor", sensor, std::string(""));
  node.get_parameter_or("fps_limit", fps_limit, -1.0);
  node.get_parameter_or("calib_path", calib_path, std::string(K2_CALIB_PATH));
  node.get_parameter_or("jpeg_quality", jpeg_quality, 90);
  node.get_parameter_or("png_level", png_level, 1);
  node.get_parameter_or("depth_method", depth_method, depthDefault);
  node.get_parameter_or("depth_device", depth_dev, -1);
  node.get_parameter_or("reg_method", reg_method, regDefault);
  node.get_parameter_or("reg_device", reg_dev, -1);
  node.get_parameter_or("max_depth", maxDepth, 12.0);
  node.get_parameter_or("min_depth", minDepth, 0.1);
  node.get_parameter_or("queue_size", queueSize, 2);
  node.get_parameter_or("bilateral_filter", bilateral_filter, true);
  node.get_parameter_or("edge_aware_filter", edge_aware_filter, true);
  node.get_parameter_or("publish_tf", publishTF, false);
  node.get_parameter_or("base_name_tf", baseNameTF, base_name);
  node.get_parameter_or("worker_threads", worker_threads, 4);

  worker_threads = std::max(1, worker_threads);
  threads.resize(worker_threads);

  OUT_INFO(node.get_logger(), "parameter:" << std::endl
           << "        base_name: " FG_CYAN << base_name << NO_COLOR << std::endl
           << "           sensor: " FG_CYAN << (sensor.empty() ? "default" : sensor) << NO_COLOR << std::endl
           << "        fps_limit: " FG_CYAN << fps_limit << NO_COLOR << std::endl
           << "       calib_path: " FG_CYAN << calib_path << NO_COLOR << std::endl
           << "     jpeg_quality: " FG_CYAN << jpeg_quality << NO_COLOR << std::endl
           << "        png_level: " FG_CYAN << png_level << NO_COLOR << std::endl
           << "     depth_method: " FG_CYAN << depth_method << NO_COLOR << std::endl
           << "     depth_device: " FG_CYAN << depth_dev << NO_COLOR << std::endl
           << "       reg_method: " FG_CYAN << reg_method << NO_COLOR << std::endl
           << "       reg_device: " FG_CYAN << reg_dev << NO_COLOR << std::endl
           << "        max_depth: " FG_CYAN << maxDepth << NO_COLOR << std::endl
           << "        min_depth: " FG_CYAN << minDepth << NO_COLOR << std::endl
           << "       queue_size: " FG_CYAN << queueSize << NO_COLOR << std::endl
           << " bilateral_filter: " FG_CYAN << (bilateral_filter ? "true" : "false") << NO_COLOR << std::endl
           << "edge_aware_filter: " FG_CYAN << (edge_aware_filter ? "true" : "false") << NO_COLOR << std::endl
           << "       publish_tf: " FG_CYAN << (publishTF ? "true" : "false") << NO_COLOR << std::endl
           << "     base_name_tf: " FG_CYAN << baseNameTF << NO_COLOR << std::endl
           << "   worker_threads: " FG_CYAN << worker_threads << NO_COLOR);

  deltaT = std::chrono::duration_cast<std::chrono::nanoseconds>(fps_limit > 0 ? 1s / fps_limit : 0s);

  if(calib_path.empty() || calib_path.back() != '/')
  {
    calib_path += '/';
  }

  if(queueSize < 1 || jpeg_quality < 1 || jpeg_quality > 100 || png_level < 0 || png_level > 9)
    throw std::invalid_argument("Expected queue_size > 0, jpeg_quality 1..100 and png_level 0..9");

  device = openDevice(sensor, depth_method, depth_dev);
  if(!device || !initDevice(sensor))
  {
    return false;
  }

  initConfig(bilateral_filter, edge_aware_filter, minDepth, maxDepth);

  initCalibration(calib_path, sensor);

  registration = std::make_unique<libfreenect2::Registration>(irParams, colorParams);

#ifdef KINECT_IMAGE_OPENCL
  const bool gpuDecoder = depth_method == "opencl" || depth_method == "clkde";
  if(gpuDecoder || reg_method == "opencl" || reg_method == "default")
  {
    try
    {
      gpu = std::make_unique<GpuState>(*this, gpuDecoder ? depth_dev : reg_dev);
      RCLCPP_INFO(node.get_logger(), "Kinect image transforms: OpenCL GPU %s",
                  gpu->transforms.device().getInfo<CL_DEVICE_NAME>().c_str());
    }
    catch(const std::exception &error)
    {
      RCLCPP_WARN(node.get_logger(), "Kinect image transforms: CPU fallback (%s)", error.what());
    }
  }
  else
    RCLCPP_INFO(node.get_logger(), "Kinect image transforms: CPU (CPU backends selected)");
#else
  RCLCPP_INFO(node.get_logger(), "Kinect image transforms: CPU (OpenCL not built)");
#endif

  if(!initRegistration(reg_method, reg_dev, maxDepth))
  {
    return false;
  }

#ifdef KINECT_CL_DEPTH_FRAMES
  if(gpu && gpu->sdkContext() && libfreenect2::setOpenCLDepthFrames(*packetPipeline, true))
    RCLCPP_INFO(node.get_logger(), "Kinect OpenCL decoder shares frame-owned depth and IR buffers");
#endif
  createCameraInfo();
  initTopics(queueSize, base_name);

  return true;
}

bool Kinect2Bridge::initRegistration(const std::string &method, const int32_t device, const double maxDepth)
{
  DepthRegistration::Method reg;

  if(method == "default")
  {
    reg = DepthRegistration::DEFAULT;
  }
  else if(method == "cpu")
  {
#ifdef DEPTH_REG_CPU
    reg = DepthRegistration::CPU;
#else
    OUT_ERROR(node.get_logger(), "CPU registration is not available!");
    return false;
#endif
  }
  else if(method == "opencl")
  {
#ifdef DEPTH_REG_OPENCL
    reg = DepthRegistration::OPENCL;
#else
    OUT_ERROR(node.get_logger(), "OpenCL registration is not available!");
    return false;
#endif
  }
  else
  {
    OUT_ERROR(node.get_logger(), "Unknown registration method: " << method);
    return false;
  }

  rclcpp::Logger logger{node.get_logger()};
  depthRegLowRes.reset(DepthRegistration::New(logger, reg));
  depthRegHighRes.reset(DepthRegistration::New(logger, reg));

#ifdef KINECT_CL_REGISTRATION_INPUT
  if(gpu)
  {
    gpu->regLow = dynamic_cast<OpenCLRegistrationInput *>(depthRegLowRes.get());
    gpu->regHigh = dynamic_cast<OpenCLRegistrationInput *>(depthRegHighRes.get());
    if(!gpu->regLow || !gpu->regHigh ||
       !gpu->regLow->useContext(gpu->transforms.context(), gpu->transforms.device(), device) ||
       !gpu->regHigh->useContext(gpu->transforms.context(), gpu->transforms.device(), device))
      gpu->regLow = gpu->regHigh = nullptr;
  }
#endif
  if(!depthRegLowRes || !depthRegHighRes ||
     !depthRegLowRes->init(logger, cameraMatrixLowRes, sizeLowRes, cameraMatrixDepth, sizeIr, distortionDepth, rotation, translation, 0.5f, maxDepth, device) ||
     !depthRegHighRes->init(logger, cameraMatrixColor, sizeColor, cameraMatrixDepth, sizeIr, distortionDepth, rotation, translation, 0.5f, maxDepth, device))
  {
    return false;
  }

  return true;
}

std::unique_ptr<libfreenect2::PacketPipeline> Kinect2Bridge::createPipeline(const std::string &method, const int32_t device)
{
  if(method == "default")
  {
#ifdef LIBFREENECT2_WITH_CUDA_SUPPORT
    return std::make_unique<libfreenect2::CudaPacketPipeline>(device);
#elif defined(LIBFREENECT2_WITH_OPENCL_SUPPORT)
    return std::make_unique<libfreenect2::OpenCLPacketPipeline>(device);
#elif defined(LIBFREENECT2_WITH_OPENGL_SUPPORT)
    return std::make_unique<libfreenect2::OpenGLPacketPipeline>();
#else
    return std::make_unique<libfreenect2::CpuPacketPipeline>();
#endif
  }
  else if(method == "cpu")
  {
    return std::make_unique<libfreenect2::CpuPacketPipeline>();
  }
  else if(method == "cuda")
  {
#ifdef LIBFREENECT2_WITH_CUDA_SUPPORT
    return std::make_unique<libfreenect2::CudaPacketPipeline>(device);
#else
    OUT_ERROR(node.get_logger(), "Cuda depth processing is not available!");
    return nullptr;
#endif
  }
  else if(method == "opencl")
  {
#ifdef LIBFREENECT2_WITH_OPENCL_SUPPORT
    return std::make_unique<libfreenect2::OpenCLPacketPipeline>(device);
#else
    OUT_ERROR(node.get_logger(), "OpenCL depth processing is not available!");
    return nullptr;
#endif
  }
  else if(method == "opengl")
  {
#ifdef LIBFREENECT2_WITH_OPENGL_SUPPORT
    return std::make_unique<libfreenect2::OpenGLPacketPipeline>();
#else
    OUT_ERROR(node.get_logger(), "OpenGL depth processing is not available!");
    return nullptr;
#endif
  }
  else if(method == "clkde")
  {
#ifdef LIBFREENECT2_WITH_OPENCL_SUPPORT
    return std::make_unique<libfreenect2::OpenCLKdePacketPipeline>(device);
#else
    OUT_ERROR(node.get_logger(), "OpenCL depth processing is not available!");
    return nullptr;
#endif
  }
  else if(method == "cudakde")
  {
#ifdef LIBFREENECT2_WITH_CUDA_SUPPORT
    return std::make_unique<libfreenect2::CudaKdePacketPipeline>(device);
#else
    OUT_ERROR(node.get_logger(), "Cuda depth processing is not available!");
    return nullptr;
#endif
  }
  else
  {
    OUT_ERROR(node.get_logger(), "Unknown depth processing method: " << method);
    return nullptr;
  }
}

void Kinect2Bridge::initConfig(const bool bilateral_filter, const bool edge_aware_filter, const double minDepth, const double maxDepth)
{
  libfreenect2::Freenect2Device::Config config;
  config.EnableBilateralFilter = bilateral_filter;
  config.EnableEdgeAwareFilter = edge_aware_filter;
  config.MinDepth = minDepth;
  config.MaxDepth = maxDepth;
  device->setConfiguration(config);
}

// image_transport and its codecs scope parameters to the resolved image topic.
std::string Kinect2Bridge::configureTransport(const std::string &topic, Image type)
{
  const auto resolved = node.get_node_topics_interface()->resolve_topic_name(topic);
  const size_t nsLength = std::string(node.get_namespace()).size();
  const size_t codecOffset = nsLength == 1 ? nsLength : nsLength + 1;
  if(resolved.size() <= codecOffset)
    throw std::invalid_argument("Image topic is too short for namespaced image_transport parameters: " + resolved);
  auto allowlistPrefix = resolved.substr(nsLength);
  if(!allowlistPrefix.empty() && allowlistPrefix.front() == '/')
    allowlistPrefix.erase(0, 1);
  std::replace(allowlistPrefix.begin(), allowlistPrefix.end(), '/', '.');
  // The Lyrical codecs skip the namespace and one slash in a non-root namespace.
  auto codecPrefix = resolved.substr(codecOffset);
  std::replace(codecPrefix.begin(), codecPrefix.end(), '/', '.');

  const bool depth = type >= DEPTH_SD && type <= DEPTH_QHD;
  const bool ir = type == IR_SD || type == IR_SD_RECT;
  const std::string transport = depth ? "compressedDepth" : "compressed";
  const std::vector<std::string> supported{"image_transport/raw", "image_transport/" + transport};
  rcl_interfaces::msg::ParameterDescriptor startup;
  startup.read_only = true;
  const auto enabled = node.declare_parameter(allowlistPrefix + ".enable_pub_plugins", supported, startup);
  if(enabled.empty() || std::any_of(enabled.begin(), enabled.end(), [&](const auto &plugin) {
       return std::find(supported.begin(), supported.end(), plugin) == supported.end();
     }))
    throw std::invalid_argument("Unsupported image_transport publisher selection for " + topic);

  if(std::find(enabled.begin(), enabled.end(), supported.back()) == enabled.end())
    return {}; // Only raw was enabled.

  const std::string codec = codecPrefix + "." + transport + ".";
  if(ir && node.declare_parameter<std::string>(codec + "format", "png", startup) != "png")
    throw std::invalid_argument("Infrared intensity requires lossless PNG on " + topic);
  if(depth)
  {
    // compressedDepth filters even integer images at depth_max (metres).
    // Keep every possible input millimetre, including zero (invalid depth).
    constexpr double maxMetres = std::numeric_limits<uint16_t>::max() / 1000.0;
    if(node.declare_parameter(codec + "depth_max", maxMetres, startup) != maxMetres)
      throw std::invalid_argument("Lossless 16UC1 depth requires depth_max=65.535 on " + topic);
  }

  // Keep the bridge-wide startup settings as defaults for plugin parameters.
  // Per-topic overrides and subsequent plugin quality updates remain available.
  auto declareLevel = [&](const std::string &name, int64_t low, int64_t high) {
    rcl_interfaces::msg::ParameterDescriptor descriptor;
    descriptor.integer_range.emplace_back().set__from_value(low).set__to_value(high).set__step(1);
    node.declare_parameter(codec + name, node.get_parameter(name).as_int(), descriptor);
  };
  declareLevel("png_level", 0, 9);
  if(!depth && !ir)
    declareLevel("jpeg_quality", 1, 100);

  // The plugin itself declares this parameter in the scope it actually reads.
  return codec + (depth ? "depth_quantization" : "jpeg_compress_bayer");
}

void Kinect2Bridge::initTopics(const int32_t queueSize, const std::string &base_name)
{
  std::vector<std::string> topics(COUNT);
  topics[IR_SD] = K2_TOPIC_SD K2_TOPIC_IMAGE_IR;
  topics[IR_SD_RECT] = K2_TOPIC_SD K2_TOPIC_IMAGE_IR K2_TOPIC_IMAGE_RECT;

  topics[DEPTH_SD] = K2_TOPIC_SD K2_TOPIC_IMAGE_DEPTH;
  topics[DEPTH_SD_RECT] = K2_TOPIC_SD K2_TOPIC_IMAGE_DEPTH K2_TOPIC_IMAGE_RECT;
  topics[DEPTH_HD] = K2_TOPIC_HD K2_TOPIC_IMAGE_DEPTH K2_TOPIC_IMAGE_RECT;
  topics[DEPTH_QHD] = K2_TOPIC_QHD K2_TOPIC_IMAGE_DEPTH K2_TOPIC_IMAGE_RECT;

  if(node.get_parameter("publish_viridis").as_bool())
    for(Image depth : {DEPTH_SD, DEPTH_SD_RECT, DEPTH_HD, DEPTH_QHD})
      topics[viridisView(depth)] = topics[depth] + "_viridis";

  topics[COLOR_SD_RECT] = K2_TOPIC_SD K2_TOPIC_IMAGE_COLOR K2_TOPIC_IMAGE_RECT;

  topics[COLOR_HD] = K2_TOPIC_HD K2_TOPIC_IMAGE_COLOR;
  topics[COLOR_HD_RECT] = K2_TOPIC_HD K2_TOPIC_IMAGE_COLOR K2_TOPIC_IMAGE_RECT;
  topics[COLOR_QHD] = K2_TOPIC_QHD K2_TOPIC_IMAGE_COLOR;
  topics[COLOR_QHD_RECT] = K2_TOPIC_QHD K2_TOPIC_IMAGE_COLOR K2_TOPIC_IMAGE_RECT;

  topics[MONO_HD] = K2_TOPIC_HD K2_TOPIC_IMAGE_MONO;
  topics[MONO_HD_RECT] = K2_TOPIC_HD K2_TOPIC_IMAGE_MONO K2_TOPIC_IMAGE_RECT;
  topics[MONO_QHD] = K2_TOPIC_QHD K2_TOPIC_IMAGE_MONO;
  topics[MONO_QHD_RECT] = K2_TOPIC_QHD K2_TOPIC_IMAGE_MONO K2_TOPIC_IMAGE_RECT;

  const image_transport::RequiredInterfaces interfaces{node};
  const auto qos = rclcpp::QoS(queueSize).reliable().durability_volatile();
  const rclcpp::PublisherOptions options{};
  imagePubs.resize(COUNT);
  for(size_t i = 0; i < COUNT; ++i)
  {
    if(topics[i].empty())
      continue;
    const auto topic = base_name + topics[i];
    const auto codecParameter = configureTransport(topic, static_cast<Image>(i));
    imagePubs[i] = image_transport::create_publisher(interfaces, topic, qos, options);
    if(!codecParameter.empty() && !node.has_parameter(codecParameter))
      throw std::runtime_error("Image transport failed to declare " + codecParameter +
          ". Check that the enabled codec is installed and includes image_transport_plugins fd3ce11 "
          "(namespaced codec parameters).");
  }

  // Each acquisition has one metadata publisher per output geometry. RGB
  // and registered depth share optical coordinates but acquire independently.
  using Info = sensor_msgs::msg::CameraInfo;
#ifdef KINECT_NATIVE_JPEG
  if(nativeColor)
  {
    const auto topic = base_name + "/hd_native/image_color";
    const auto codecParameter = configureTransport(topic, COLOR_HD);
    const auto formatParameter = codecParameter.empty() ? std::string() :
        codecParameter.substr(0, codecParameter.rfind('.') + 1) + "format";
    nativeColor->advertise(topic, qos, formatParameter, baseNameTF + "_rgb_native_optical_frame", colorParams);
    if(!codecParameter.empty() && !node.has_parameter(codecParameter))
      throw std::runtime_error("Native color requires a compatible compressed image transport");
  }
#endif
  infoHDPub = node.create_publisher<Info>(base_name + K2_TOPIC_HD + K2_TOPIC_INFO, qos, options);
  infoQHDPub = node.create_publisher<Info>(base_name + K2_TOPIC_QHD + K2_TOPIC_INFO, qos, options);
  infoIRPub = node.create_publisher<Info>(base_name + K2_TOPIC_SD + K2_TOPIC_INFO, qos, options);
  infoHDDepthPub = node.create_publisher<Info>(base_name + K2_TOPIC_HD + "/depth_camera_info", qos, options);
  infoQHDDepthPub = node.create_publisher<Info>(base_name + K2_TOPIC_QHD + "/depth_camera_info", qos, options);
}

void Kinect2Bridge::startTimers()
{
  auto callback = [gate = callbacks](void (Kinect2Bridge::*method)()) {
    return [gate, method] {
      std::lock_guard lock(gate->mutex);
      auto *bridge = gate->bridge;
      if(!bridge)
        return;
      try
      {
        if(!bridge->hasFailed())
          (bridge->*method)();
      }
      catch(const std::exception &error)
      {
        bridge->fail(error.what());
      }
      catch(...)
      {
        bridge->fail("Unknown Kinect timer failure");
      }
      // An executor thread can reap a failed component without joining itself
      // or shutting down the container. The gate already excludes teardown.
      if(bridge->hasFailed())
        bridge->cleanup();
    };
  };
  checkTimer = node.create_wall_timer(100ms, callback(&Kinect2Bridge::callbackStatus));
  mainTimer = node.create_wall_timer(10ms, callback(&Kinect2Bridge::main));
}

std::unique_ptr<libfreenect2::Freenect2Device> Kinect2Bridge::openDevice(
    std::string &sensor, const std::string &method, int32_t depthDevice)
{
  bool deviceFound = false;
  const int numOfDevs = freenect2.enumerateDevices();

  if(numOfDevs <= 0)
  {
    OUT_ERROR(node.get_logger(), "no Kinect2 devices found!");
    return nullptr;
  }

  if(sensor.empty())
  {
    sensor = freenect2.getDefaultDeviceSerialNumber();
  }

  OUT_INFO(node.get_logger(), "Kinect2 devices found: ");
  for(int i = 0; i < numOfDevs; ++i)
  {
    const std::string &s = freenect2.getDeviceSerialNumber(i);
    deviceFound = deviceFound || s == sensor;
    OUT_INFO(node.get_logger(), "  " << i << ": " FG_CYAN << s << (s == sensor ? FG_YELLOW " (selected)" : "") << NO_COLOR);
  }

  if(!deviceFound)
  {
    OUT_ERROR(node.get_logger(), "Device with serial '" << sensor << "' not found!");
    return nullptr;
  }

  auto pipeline = createPipeline(method, depthDevice);
  if(!pipeline)
    return nullptr;

  // openDevice consumes the pipeline even when it fails.
  auto *candidate = pipeline.release();
  std::unique_ptr<libfreenect2::Freenect2Device> opened(freenect2.openDevice(sensor, candidate));
  if(opened)
    packetPipeline = candidate;
  return opened;
}

bool Kinect2Bridge::initDevice(const std::string &sensor)
{
  colorStream.listener = std::make_unique<libfreenect2::SyncMultiFrameListener>(Frame::Color);
  depthStream.listener = std::make_unique<libfreenect2::SyncMultiFrameListener>(Frame::Ir | Frame::Depth);
  if(node.get_parameter("publish_native_color").as_bool())
  {
#ifdef KINECT_NATIVE_JPEG
    nativeColor = std::make_unique<NativeColor>(node, colorStream);
    device->setColorFrameListener(nativeColor.get());
#else
    throw std::runtime_error("Native color requires the libfreenect2 packet listener and image_transport JPEG suppliers");
#endif
  }
  else
    device->setColorFrameListener(&colorStream);
  device->setIrAndDepthFrameListener(&depthStream);

  OUT_INFO(node.get_logger(), "starting kinect2");
  if(!device->start())
  {
    OUT_ERROR(node.get_logger(), "could not start device!");
    return false;
  }

  deviceActive = true;
  OUT_INFO(node.get_logger(), "device serial: " FG_CYAN << sensor << NO_COLOR);
  OUT_INFO(node.get_logger(), "device firmware: " FG_CYAN << device->getFirmwareVersion() << NO_COLOR);

  colorParams = device->getColorCameraParams();
  irParams = device->getIrCameraParams();

  if(!device->stop())
  {
    OUT_ERROR(node.get_logger(), "could not stop device!");
    return false;
  }

  deviceActive = false;

  OUT_DEBUG(node.get_logger(), "default ir camera parameters: ");
  OUT_DEBUG(node.get_logger(), "fx: " FG_CYAN << irParams.fx << NO_COLOR ", fy: " FG_CYAN << irParams.fy << NO_COLOR ", cx: " FG_CYAN << irParams.cx << NO_COLOR ", cy: " FG_CYAN << irParams.cy << NO_COLOR);
  OUT_DEBUG(node.get_logger(), "k1: " FG_CYAN << irParams.k1 << NO_COLOR ", k2: " FG_CYAN << irParams.k2 << NO_COLOR ", p1: " FG_CYAN << irParams.p1 << NO_COLOR ", p2: " FG_CYAN << irParams.p2 << NO_COLOR ", k3: " FG_CYAN << irParams.k3 << NO_COLOR);

  OUT_DEBUG(node.get_logger(), "default color camera parameters: ");
  OUT_DEBUG(node.get_logger(), "fx: " FG_CYAN << colorParams.fx << NO_COLOR ", fy: " FG_CYAN << colorParams.fy << NO_COLOR ", cx: " FG_CYAN << colorParams.cx << NO_COLOR ", cy: " FG_CYAN << colorParams.cy << NO_COLOR);

  cameraMatrixColor = cv::Mat::eye(3, 3, CV_64F);
  distortionColor = cv::Mat::zeros(1, 5, CV_64F);

  cameraMatrixColor.at<double>(0, 0) = colorParams.fx;
  cameraMatrixColor.at<double>(1, 1) = colorParams.fy;
  cameraMatrixColor.at<double>(0, 2) = colorParams.cx;
  cameraMatrixColor.at<double>(1, 2) = colorParams.cy;
  cameraMatrixColor.at<double>(2, 2) = 1;

  cameraMatrixIr = cv::Mat::eye(3, 3, CV_64F);
  distortionIr = cv::Mat::zeros(1, 5, CV_64F);

  cameraMatrixIr.at<double>(0, 0) = irParams.fx;
  cameraMatrixIr.at<double>(1, 1) = irParams.fy;
  cameraMatrixIr.at<double>(0, 2) = irParams.cx;
  cameraMatrixIr.at<double>(1, 2) = irParams.cy;
  cameraMatrixIr.at<double>(2, 2) = 1;

  distortionIr.at<double>(0, 0) = irParams.k1;
  distortionIr.at<double>(0, 1) = irParams.k2;
  distortionIr.at<double>(0, 2) = irParams.p1;
  distortionIr.at<double>(0, 3) = irParams.p2;
  distortionIr.at<double>(0, 4) = irParams.k3;

  cameraMatrixDepth = cameraMatrixIr.clone();
  distortionDepth = distortionIr.clone();

  rotation = cv::Mat::eye(3, 3, CV_64F);
  translation = cv::Mat::zeros(3, 1, CV_64F);
  return true;
}

void Kinect2Bridge::initCalibration(const std::string &calib_path, const std::string &sensor)
{
  std::string calibPath = calib_path + sensor + '/';

  struct stat fileStat;
  bool calibDirNotFound = stat(calibPath.c_str(), &fileStat) != 0 || !S_ISDIR(fileStat.st_mode);
  if(calibDirNotFound || !loadCalibrationFile(calibPath + K2_CALIB_COLOR, cameraMatrixColor, distortionColor))
  {
    OUT_WARN(node.get_logger(), "using sensor defaults for color intrinsic parameters.");
  }

  if(calibDirNotFound || !loadCalibrationFile(calibPath + K2_CALIB_IR, cameraMatrixDepth, distortionDepth))
  {
    OUT_WARN(node.get_logger(), "using sensor defaults for ir intrinsic parameters.");
  }

  if(calibDirNotFound || !loadCalibrationPoseFile(calibPath + K2_CALIB_POSE, rotation, translation))
  {
    OUT_WARN(node.get_logger(), "using defaults for rotation and translation.");
  }

  if(calibDirNotFound || !loadCalibrationDepthFile(calibPath + K2_CALIB_DEPTH, depthShift))
  {
    OUT_WARN(node.get_logger(), "using defaults for depth shift.");
    depthShift = std::chrono::nanoseconds{};
  }

  cameraMatrixLowRes = cameraMatrixColor.clone();
  cameraMatrixLowRes.at<double>(0, 0) /= 2;
  cameraMatrixLowRes.at<double>(1, 1) /= 2;
  cameraMatrixLowRes.at<double>(0, 2) /= 2;
  cameraMatrixLowRes.at<double>(1, 2) /= 2;

  const int mapType = CV_16SC2;
  cv::initUndistortRectifyMap(cameraMatrixColor, distortionColor, cv::Mat(), cameraMatrixColor, sizeColor, mapType, map1Color, map2Color);
  cv::initUndistortRectifyMap(cameraMatrixIr, distortionIr, cv::Mat(), cameraMatrixIr, sizeIr, mapType, map1Ir, map2Ir);
  cv::initUndistortRectifyMap(cameraMatrixColor, distortionColor, cv::Mat(), cameraMatrixLowRes, sizeLowRes, mapType, map1LowRes, map2LowRes);

  OUT_DEBUG(node.get_logger(), "camera parameters used:");
  OUT_DEBUG(node.get_logger(), "camera matrix color:" FG_CYAN << std::endl << cameraMatrixColor << NO_COLOR);
  OUT_DEBUG(node.get_logger(), "distortion coefficients color:" FG_CYAN << std::endl << distortionColor << NO_COLOR);
  OUT_DEBUG(node.get_logger(), "camera matrix ir:" FG_CYAN << std::endl << cameraMatrixIr << NO_COLOR);
  OUT_DEBUG(node.get_logger(), "distortion coefficients ir:" FG_CYAN << std::endl << distortionIr << NO_COLOR);
  OUT_DEBUG(node.get_logger(), "camera matrix depth:" FG_CYAN << std::endl << cameraMatrixDepth << NO_COLOR);
  OUT_DEBUG(node.get_logger(), "distortion coefficients depth:" FG_CYAN << std::endl << distortionDepth << NO_COLOR);
  OUT_DEBUG(node.get_logger(), "rotation:" FG_CYAN << std::endl << rotation << NO_COLOR);
  OUT_DEBUG(node.get_logger(), "translation:" FG_CYAN << std::endl << translation << NO_COLOR);
  OUT_DEBUG(node.get_logger(), "depth shift:" FG_CYAN << std::endl << depthShift.count() << NO_COLOR);
}

bool Kinect2Bridge::loadCalibrationFile(const std::string &filename, cv::Mat &cameraMatrix, cv::Mat &distortion) const
{
  cv::FileStorage fs;
  if(fs.open(filename, cv::FileStorage::READ))
  {
    fs[K2_CALIB_CAMERA_MATRIX] >> cameraMatrix;
    fs[K2_CALIB_DISTORTION] >> distortion;
    fs.release();
  }
  else
  {
    OUT_ERROR(node.get_logger(), "can't open calibration file: " << filename);
    return false;
  }
  return true;
}

bool Kinect2Bridge::loadCalibrationPoseFile(const std::string &filename, cv::Mat &rotation, cv::Mat &translation) const
{
  cv::FileStorage fs;
  if(fs.open(filename, cv::FileStorage::READ))
  {
    fs[K2_CALIB_ROTATION] >> rotation;
    fs[K2_CALIB_TRANSLATION] >> translation;
    fs.release();
  }
  else
  {
    OUT_ERROR(node.get_logger(), "can't open calibration pose file: " << filename);
    return false;
  }
  return true;
}

bool Kinect2Bridge::loadCalibrationDepthFile(const std::string &filename, std::chrono::nanoseconds &depthShift) const
{
  cv::FileStorage fs;
  if(fs.open(filename, cv::FileStorage::READ))
  {
    double _depthShift;
    fs[K2_CALIB_DEPTH_SHIFT] >> _depthShift;
    depthShift = std::chrono::duration_cast<std::chrono::nanoseconds>(std::chrono::duration<double>(_depthShift));
    fs.release();
  }
  else
  {
    OUT_ERROR(node.get_logger(), "can't open calibration depth file: " << filename);
    return false;
  }
  return true;
}

void Kinect2Bridge::createCameraInfo()
{
  cv::Mat projColor = cv::Mat::zeros(3, 4, CV_64F);
  cv::Mat projIr = cv::Mat::zeros(3, 4, CV_64F);
  cv::Mat projLowRes = cv::Mat::zeros(3, 4, CV_64F);

  cameraMatrixColor.copyTo(projColor(cv::Rect(0, 0, 3, 3)));
  cameraMatrixIr.copyTo(projIr(cv::Rect(0, 0, 3, 3)));
  cameraMatrixLowRes.copyTo(projLowRes(cv::Rect(0, 0, 3, 3)));

  createCameraInfo(sizeColor, cameraMatrixColor, distortionColor, cv::Mat::eye(3, 3, CV_64F), projColor, infoHD);
  createCameraInfo(sizeIr, cameraMatrixIr, distortionIr, cv::Mat::eye(3, 3, CV_64F), projIr, infoIR);
  createCameraInfo(sizeLowRes, cameraMatrixLowRes, distortionColor, cv::Mat::eye(3, 3, CV_64F), projLowRes, infoQHD);
}

void Kinect2Bridge::createCameraInfo(const cv::Size &size, const cv::Mat &cameraMatrix, const cv::Mat &distortion, const cv::Mat &rotation, const cv::Mat &projection, sensor_msgs::msg::CameraInfo &cameraInfo) const
{
  cameraInfo.height = size.height;
  cameraInfo.width = size.width;

  const double *itC = cameraMatrix.ptr<double>(0, 0);
  for(size_t i = 0; i < 9; ++i, ++itC)
  {
    cameraInfo.k[i] = *itC;
  }

  const double *itR = rotation.ptr<double>(0, 0);
  for(size_t i = 0; i < 9; ++i, ++itR)
  {
    cameraInfo.r[i] = *itR;
  }

  const double *itP = projection.ptr<double>(0, 0);
  for(size_t i = 0; i < 12; ++i, ++itP)
  {
    cameraInfo.p[i] = *itP;
  }

  cameraInfo.distortion_model = "plumb_bob";
  cameraInfo.d.resize(distortion.total());
  const double *itD = distortion.ptr<double>(0, 0);
  for(size_t i = 0; i < cameraInfo.d.size(); ++i, ++itD)
  {
    cameraInfo.d[i] = *itD;
  }
}

void Kinect2Bridge::callbackStatus()
{
  bool color, depth;
  {
    std::lock_guard lock(stateMutex);
    if(session != Session::Running)
      return;
    updateStatus(color, depth);
    if(color == colorStream.enabled && depth == depthStream.enabled)
      return;
    colorStream.enabled = colorStream.pending = false;
    depthStream.enabled = depthStream.pending = false;
  }

  if(deviceActive)
  {
    if(!device->stop())
      throw std::runtime_error("Could not stop Kinect streams");
    deviceActive = false;
  }
  if((color || depth) && session == Session::Running)
  {
    if(!device->startStreams(color, depth))
      throw std::runtime_error("Could not start Kinect streams");
    deviceActive = true;
    std::lock_guard lock(stateMutex);
    colorStream.enabled = colorStream.pending = color;
    depthStream.enabled = depthStream.pending = depth;
  }
}

void Kinect2Bridge::updateStatus(bool &isSubscribedColor, bool &isSubscribedDepth)
{
  isSubscribedColor = infoHDPub->get_subscription_count() || infoQHDPub->get_subscription_count();
  isSubscribedDepth = infoIRPub->get_subscription_count() || infoHDDepthPub->get_subscription_count() ||
                      infoQHDDepthPub->get_subscription_count();
  for(size_t i = 0; i < COUNT; ++i)
  {
    const bool requested = imagePubs[i] && imagePubs[i].getNumSubscribers() != 0;
    if(i == COLOR_SD_RECT && requested && !status[i])
    {
      std::lock_guard lock(lockRegSD);
      color.format = Frame::Invalid; // Wait for current RGB after a subscriber reconnects.
    }
    status[i] = requested;
    if(requested && i <= COLOR_SD_RECT)
      isSubscribedDepth = true;
    if(requested && i >= COLOR_SD_RECT)
      isSubscribedColor = true;
  }
#ifdef KINECT_NATIVE_JPEG
  if(nativeColor)
  {
    const bool legacyPixels = std::find(status.begin() + COLOR_SD_RECT, status.end(), true) != status.end();
    const bool nativeDemand = nativeColor->updateDemand(legacyPixels, isSubscribedColor && !legacyPixels);
    isSubscribedColor |= nativeDemand;
  }
#endif
}

void Kinect2Bridge::main()
{
  std::lock_guard lock(stateMutex);
  const auto now = std::chrono::steady_clock::now();
  if(!deviceActive)
    nextFrame = now + 10ms + deltaT;
  else if(now >= nextFrame)
  {
    colorStream.pending = colorStream.enabled;
    depthStream.pending = depthStream.enabled;
    nextFrame += deltaT;
  }
}

void Kinect2Bridge::threadDispatcher(const size_t id)
{
  try
  {
    setThreadName("Worker" + std::to_string(id));
    int oldNice = nice(0);
    oldNice = nice(19 - oldNice);
    Stream &first = (id % 2 == 0) ? depthStream : colorStream;
    Stream &second = (id % 2 == 0) ? colorStream : depthStream;
    while(session == Session::Running)
    {
      const bool receivedFirst = receive(first);
      if(!receive(second) && !receivedFirst)
        std::this_thread::sleep_for(1ms);
    }
  }
  catch(const std::exception &error)
  {
    fail(error.what());
  }
  catch(...)
  {
    fail("Unknown Kinect worker failure");
  }
}

bool Kinect2Bridge::receive(Stream &stream)
{
  std::unique_lock acquisition(stream.acquisition, std::try_to_lock);
  if(!acquisition)
    return false;

  std::vector<bool> requested;
  {
    std::lock_guard lock(stateMutex);
    // Only this reader can clear readiness. Some SDK builds ignore timed
    // waits, so never enter the SDK wait until a complete set is available.
    if(session != Session::Running || !stream.pending || !stream.listener->hasNewFrame())
      return false;
    stream.pending = false;
    requested = status;
  }

  const bool isColor = &stream == &colorStream;
  std_msgs::msg::Header header;
  std::vector<cv::Mat> images(COUNT);
  cv::Mat depth;
  NativeColorSample native;
  ImageMessages messages(COUNT);
#ifdef KINECT_IMAGE_OPENCL
  GpuFrame gpuFrame;
#endif
  {
    AcquiredFrames acquired{*stream.listener, {}};
    acquired.listener.waitForNewFrame(acquired.frames);
    // Host ROS time when the SDK frame set is acquired. Derivatives inherit
    // this stamp; independent RGB and depth acquisitions are never paired here.
    header.stamp = node.now();
#ifdef KINECT_NATIVE_JPEG
    // A newly connected legacy reader can see a capture for which the SDK
    // already skipped decode. Only publish representations from this capture.
    const bool encodedOnly = isColor && nativeColor &&
        !NativeColor::acquire(*acquired.frames.at(Frame::Color), native);
    if(encodedOnly)
      std::fill(requested.begin() + COLOR_SD_RECT, requested.end(), false);
    else
#endif
#ifdef KINECT_IMAGE_OPENCL
    if(gpu)
      acquireGpu(acquired.frames, isColor, requested, gpuFrame, native);
    else
#endif
    if(isColor)
      copyColor(acquired.frames, images, requested);
    else
      copyIrDepth(acquired.frames, depth, images, requested);
  }
  const size_t frame = stream.received++;
  acquisition.unlock();

#ifdef KINECT_IMAGE_OPENCL
  if(gpu)
  {
    try
    {
      processGpu(gpuFrame, isColor, requested, images, native, messages);
      // Every requested host readback has completed. DDS publication may
      // block, so return SDK pool slots before waiting for ordered output.
      gpuFrame.depthOwner.reset();
      gpuFrame.irOwner.reset();
    }
    catch(...)
    {
      // Even if an intermediate enqueue fails, queued reads of SDK slots
      // must complete before the failing worker unwinds its frame owners.
      if(gpuFrame.depthOwner || gpuFrame.irOwner)
        gpu->depthQueue.finish();
      throw;
    }
  }
  else
#endif
  if(isColor)
    processColor(images, requested);
  else
    processIrDepth(depth, images, requested);

  if(!isColor)
  {
    for(Image source : {DEPTH_SD, DEPTH_SD_RECT, DEPTH_HD, DEPTH_QHD})
    {
      const auto preview = viridisView(source);
      if(requested[preview] && !messages[preview])
      {
        images[preview] = prepareImage(preview, images[source].size(), messages[preview]);
        renderDepthViridis(images[source], images[preview]);
      }
    }
  }

  publishImages(images, header, requested, frame, stream, isColor ? COLOR_HD : IR_SD, isColor ? COUNT : COLOR_HD, std::move(native), std::move(messages));
  return true;
}

#ifdef KINECT_IMAGE_OPENCL
void Kinect2Bridge::acquireGpu(libfreenect2::FrameMap &frames, bool isColor,
                              const std::vector<bool> &requested, GpuFrame &input, NativeColorSample &native)
{
  if(isColor)
  {
#ifdef KINECT_VA_COLOR
    Frame *source = frames.at(Frame::Color);
#ifdef KINECT_NATIVE_JPEG
    if(source)
      source = &NativeColor::source(*source);
#endif
    auto *surface = dynamic_cast<libfreenect2::VaapiSurfaceFrame *>(source);
    const auto &frame = checkedFrame(frames, Frame::Color, sizeColor, surface != nullptr);
    input.packNative = surface && native.raw;
#else
    const auto &frame = checkedFrame(frames, Frame::Color, sizeColor);
#endif
    if(input.packNative || std::find(requested.begin() + COLOR_SD_RECT, requested.end(), true) != requested.end())
    {
      unsigned char *host = frame.data;
#ifdef KINECT_VA_COLOR
      if(surface)
      {
        if(gpu->vaColor)
          input.color = gpu->vaColor->copy(*surface);
        if(input.color())
        {
          if(!gpu->loggedSurface.exchange(true))
            RCLCPP_INFO(node.get_logger(), "Kinect color: acquired VA ARGB and copied to an OpenCL buffer");
        }
        else
        {
          if(!surface->readBGRX())
            throw std::runtime_error("Could not read the Kinect VA surface after OpenCL import failed");
          host = surface->data;
          if(!gpu->loggedSurfaceFallback.exchange(true))
            RCLCPP_WARN(node.get_logger(), "Kinect color: using VA host BGRX after unsupported surface import");
        }
      }
#endif
      if(!input.color())
        input.color = gpu->transforms.upload(cv::Mat(sizeColor, CV_8UC4, host));
      input.rgbx = frame.format == Frame::RGBX;
      if(requested[COLOR_SD_RECT])
      {
        std::lock_guard lock(lockRegSD);
        gpu->cachedColor = input.color;
        color.format = frame.format;
      }
    }
  }
  else
  {
    auto acquire = [&](Frame::Type type, bool required, cl::Buffer &pixels, std::unique_ptr<Frame> &owner) {
#ifdef KINECT_CL_DEPTH_FRAMES
      auto *source = dynamic_cast<libfreenect2::OpenCLDepthFrame *>(frames.at(type));
      if(source)
      {
        checkedFrame(frames, type, sizeIr, true);
        if(!required)
          return;
        pixels = cl::Buffer(source->buffer(), true);
        cl::Event ready(source->ready(), true);
        if(!pixels() || !ready() || pixels.getInfo<CL_MEM_CONTEXT>()() != gpu->transforms.context()() ||
           ready.getInfo<CL_EVENT_CONTEXT>()() != gpu->transforms.context()() ||
           pixels.getInfo<CL_MEM_SIZE>() < sizeIr.area() * sizeof(float))
          throw std::runtime_error("Invalid OpenCL depth frame or context");
        std::vector<cl::Event> wait{ready};
        checkCl(gpu->depthQueue.enqueueBarrierWithWaitList(&wait), "wait for Kinect depth decode");
        owner.reset(source);
        frames.at(type) = nullptr; // worker owns the pool slot through final use
        return;
      }
#endif
      const auto &frame = checkedFrame(frames, type, sizeIr);
      if(required)
        pixels = gpu->transforms.upload(cv::Mat(sizeIr, CV_32FC1, frame.data));
    };
    acquire(Frame::Ir, requested[IR_SD] || requested[IR_SD_RECT], input.ir, input.irOwner);
    acquire(Frame::Depth, std::find(requested.begin() + DEPTH_SD, requested.begin() + COLOR_HD, true) !=
            requested.begin() + COLOR_HD, input.depth, input.depthOwner);
  }
}

void Kinect2Bridge::processGpu(const GpuFrame &input, bool isColor, std::vector<bool> &requested,
                              std::vector<cv::Mat> &images, NativeColorSample &native, ImageMessages &messages)
{
  using View = ImageTransformsOpenCL::View;
  auto output = [&](Image image, cv::Size size) -> cv::Mat * {
    if(!requested[image])
      return nullptr;
    images[image] = prepareImage(image, size, messages[image]);
    return &images[image];
  };
  if(isColor)
  {
    if(input.packNative)
    {
      cv::Mat pixels(sizeColor, CV_8UC3, native.raw->data.data());
      gpu->transforms.color(gpu->colorQueue, input.color, input.rgbx, sizeColor, View::SensorNative,
                            &pixels, nullptr);
    }
    if(std::find(requested.begin() + COLOR_HD, requested.end(), true) == requested.end())
      return;
    auto view = [&](View geometry, Image bgr, Image mono) {
      const auto size = geometry == View::HalfArea || geometry == View::RectifiedQHD ? sizeLowRes : sizeColor;
      gpu->transforms.color(gpu->colorQueue, input.color, input.rgbx, sizeColor, geometry,
                            output(bgr, size), output(mono, size));
    };
    view(View::Native, COLOR_HD, MONO_HD);
    view(View::RectifiedHD, COLOR_HD_RECT, MONO_HD_RECT);
    view(View::HalfArea, COLOR_QHD, MONO_QHD);
    view(View::RectifiedQHD, COLOR_QHD_RECT, MONO_QHD_RECT);
    if(!gpu->loggedColor.exchange(true))
      RCLCPP_INFO(node.get_logger(), "Completed Kinect RGB OpenCL transform and readback");
    return;
  }

  if(requested[COLOR_SD_RECT])
  {
    Frame::Format format;
    cl::Buffer registered;
    {
      std::lock_guard lock(lockRegSD);
      format = color.format;
      if(format != Frame::Invalid)
        registered = gpu->registration.apply(gpu->depthQueue, gpu->cachedColor, input.depth);
    }
    if(format == Frame::Invalid)
      requested[COLOR_SD_RECT] = false;
    else
    {
      gpu->transforms.color(gpu->depthQueue, registered, format == Frame::RGBX, sizeIr,
                            View::Native, output(COLOR_SD_RECT, sizeIr), nullptr);
      if(!gpu->loggedRegisteredColor.exchange(true))
        RCLCPP_INFO(node.get_logger(), "Completed Kinect SD color registration and packing on OpenCL");
    }
  }

  gpu->transforms.scalar(gpu->depthQueue, input.ir, false, output(IR_SD, sizeIr), output(IR_SD_RECT, sizeIr));
  const bool registers = needsDepth(requested, DEPTH_HD) || needsDepth(requested, DEPTH_QHD);
  auto *rawPreview = output(VIRIDIS_SD, sizeIr);
  auto *rectPreview = output(VIRIDIS_SD_RECT, sizeIr);
#ifdef KINECT_CL_REGISTRATION_INPUT
  if(registers && gpu->regLow && gpu->regHigh)
  {
    cl::Buffer prepared;
    cl::Event ready;
    gpu->transforms.scalar(gpu->depthQueue, input.depth, true, output(DEPTH_SD, sizeIr),
                           output(DEPTH_SD_RECT, sizeIr), &prepared, &ready, rawPreview, rectPreview);
    auto publishRegistered = [&](Image view, OpenCLRegistrationInput &backend, std::mutex &mutex) {
      if(!needsDepth(requested, view))
        return;
      std::lock_guard lock(mutex);
      auto logger = node.get_logger();
      auto *destination = output(view, view == DEPTH_HD ? sizeColor : sizeLowRes);
      if(!backend.registerBuffer(logger, prepared, ready, destination ? *destination : images[view]))
        throw std::runtime_error("Shared Kinect depth registration failed");
    };
    publishRegistered(DEPTH_QHD, *gpu->regLow, lockRegLowRes);
    publishRegistered(DEPTH_HD, *gpu->regHigh, lockRegHighRes);
    return;
  }
#endif
  const bool needsNative = requested[DEPTH_SD] || registers;
  auto *raw = output(DEPTH_SD, sizeIr);
  gpu->transforms.scalar(gpu->depthQueue, input.depth, true,
                         !raw && registers ? &images[DEPTH_SD] : raw, output(DEPTH_SD_RECT, sizeIr),
                         nullptr, nullptr, rawPreview, rectPreview);
  if((input.ir() || needsNative || requested[DEPTH_SD_RECT]) && !gpu->loggedScalar.exchange(true))
    RCLCPP_INFO(node.get_logger(), "Completed Kinect IR/depth OpenCL transform and readback");
  processRegisteredDepth(images[DEPTH_SD], requested, images);
}
#endif

void Kinect2Bridge::copyIrDepth(const libfreenect2::FrameMap &frames, cv::Mat &depth, std::vector<cv::Mat> &images, const std::vector<bool> &status)
{
  const auto &irFrame = checkedFrame(frames, Frame::Ir, sizeIr);
  const auto &depthFrame = checkedFrame(frames, Frame::Depth, sizeIr);
  if(std::find(status.begin() + DEPTH_SD, status.begin() + COLOR_HD, true) != status.begin() + COLOR_HD)
    cv::Mat(sizeIr, CV_32FC1, depthFrame.data).copyTo(depth);
  if(status[IR_SD] || status[IR_SD_RECT])
    cv::Mat(sizeIr, CV_32FC1, irFrame.data).convertTo(images[IR_SD], CV_16U);
}

void Kinect2Bridge::copyColor(const libfreenect2::FrameMap &frames, std::vector<cv::Mat> &images, const std::vector<bool> &status)
{
  const auto &frame = checkedFrame(frames, Frame::Color, sizeColor);
  if(status[COLOR_SD_RECT])
  {
    std::lock_guard lock(lockRegSD);
    memcpy(color.data, frame.data, frame.width * frame.height * frame.bytes_per_pixel);
    color.format = frame.format;
  }
  if(status[COLOR_HD] || status[COLOR_HD_RECT] || status[COLOR_QHD] || status[COLOR_QHD_RECT] ||
     status[MONO_HD] || status[MONO_HD_RECT] || status[MONO_QHD] || status[MONO_QHD_RECT])
  {
    cv::Mat tmp;
    cv::flip(cv::Mat(sizeColor, CV_8UC4, frame.data), tmp, 1);
    cv::cvtColor(tmp, images[COLOR_HD], frame.format == Frame::BGRX ? cv::COLOR_BGRA2BGR : cv::COLOR_RGBA2BGR);
  }
}

Frame::Format Kinect2Bridge::registerColor(const cv::Mat &depth, Frame &registered)
{
  std::lock_guard lock(lockRegSD);
  // The SDK initializes format to Invalid. copyColor installs pixels and
  // their format together. Return the format of this particular result.
  if(color.format != Frame::Invalid)
  {
    Frame depthFrame(sizeIr.width, sizeIr.height, 4, depth.data); // borrows depth for apply()
    Frame undistorted(sizeIr.width, sizeIr.height, 4);
    registration->apply(&color, &depthFrame, &undistorted, &registered);
  }
  return color.format;
}

void Kinect2Bridge::processIrDepth(const cv::Mat &depth, std::vector<cv::Mat> &images, std::vector<bool> &status)
{
  // COLOR registered to depth
  if(status[COLOR_SD_RECT])
  {
    Frame registered(sizeIr.width, sizeIr.height, 4);
    const auto format = registerColor(depth, registered);
    if(format == Frame::Invalid)
      status[COLOR_SD_RECT] = false;
    else
    {
      cv::Mat tmp;
      cv::flip(cv::Mat(sizeIr, CV_8UC4, registered.data), tmp, 1);
      cv::cvtColor(tmp, images[COLOR_SD_RECT], format == Frame::BGRX ? cv::COLOR_BGRA2BGR : cv::COLOR_RGBA2BGR);
    }
  }

  // IR
  if(status[IR_SD] || status[IR_SD_RECT])
  {
    cv::flip(images[IR_SD], images[IR_SD], 1);
  }
  if(status[IR_SD_RECT])
  {
    cv::remap(images[IR_SD], images[IR_SD_RECT], map1Ir, map2Ir, cv::INTER_AREA);
  }

  // DEPTH
  if(std::find(status.begin() + DEPTH_SD, status.begin() + COLOR_SD_RECT, true) == status.begin() + COLOR_SD_RECT)
    return;
  auto &mirrored = images[DEPTH_SD];
  depth.convertTo(mirrored, CV_16U);
  cv::flip(mirrored, mirrored, 1);
  if(needsDepth(status, DEPTH_SD_RECT))
    cv::remap(mirrored, images[DEPTH_SD_RECT], map1Ir, map2Ir, cv::INTER_NEAREST);
  processRegisteredDepth(mirrored, status, images);
}

void Kinect2Bridge::processRegisteredDepth(const cv::Mat &depthShifted, const std::vector<bool> &status,
                                              std::vector<cv::Mat> &images)
{
  if(needsDepth(status, DEPTH_QHD))
  {
    std::lock_guard lock(lockRegLowRes);
    registerDepth(*depthRegLowRes, node.get_logger(), depthShifted, sizeLowRes, images[DEPTH_QHD]);
  }
  if(needsDepth(status, DEPTH_HD))
  {
    std::lock_guard lock(lockRegHighRes);
    registerDepth(*depthRegHighRes, node.get_logger(), depthShifted, sizeColor, images[DEPTH_HD]);
  }
}

void Kinect2Bridge::processColor(std::vector<cv::Mat> &images, const std::vector<bool> &status)
{
  // COLOR
  if(status[COLOR_HD_RECT] || status[MONO_HD_RECT])
  {
    cv::remap(images[COLOR_HD], images[COLOR_HD_RECT], map1Color, map2Color, cv::INTER_AREA);
  }
  if(status[COLOR_QHD] || status[MONO_QHD])
  {
    cv::resize(images[COLOR_HD], images[COLOR_QHD], sizeLowRes, 0, 0, cv::INTER_AREA);
  }
  if(status[COLOR_QHD_RECT] || status[MONO_QHD_RECT])
  {
    cv::remap(images[COLOR_HD], images[COLOR_QHD_RECT], map1LowRes, map2LowRes, cv::INTER_AREA);
  }

  // MONO
  if(status[MONO_HD])
  {
    cv::cvtColor(images[COLOR_HD], images[MONO_HD], cv::COLOR_BGR2GRAY);
  }
  if(status[MONO_HD_RECT])
  {
    cv::cvtColor(images[COLOR_HD_RECT], images[MONO_HD_RECT], cv::COLOR_BGR2GRAY);
  }
  if(status[MONO_QHD])
  {
    cv::cvtColor(images[COLOR_QHD], images[MONO_QHD], cv::COLOR_BGR2GRAY);
  }
  if(status[MONO_QHD_RECT])
  {
    cv::cvtColor(images[COLOR_QHD_RECT], images[MONO_QHD_RECT], cv::COLOR_BGR2GRAY);
  }
}

void Kinect2Bridge::publishImages(const std::vector<cv::Mat> &images, const std_msgs::msg::Header &header, const std::vector<bool> &status, const size_t frame, Stream &stream, const size_t begin, const size_t end, NativeColorSample native, ImageMessages imageMsgs)
{
  auto irHeader = header;
  irHeader.frame_id = baseNameTF + K2_TF_IR_OPT_FRAME;
  auto rgbHeader = header;
  rgbHeader.frame_id = baseNameTF + K2_TF_RGB_OPT_FRAME;

  for(size_t i = begin; i < end; ++i)
  {
    if(!status[i])
      continue;
    const bool irGeometry = i < DEPTH_HD || i == VIRIDIS_SD || i == VIRIDIS_SD_RECT || i == COLOR_SD_RECT;
    const auto &opticalHeader = irGeometry ? irHeader : rgbHeader;
    finishImage(images[i], opticalHeader, static_cast<Image>(i), imageMsgs[i]);
  }

  {
    std::unique_lock lock(stateMutex);
    publicationChanged.wait(lock, [&] { return session != Session::Running || frame == stream.published; });
    if(session != Session::Running)
      return;
  }
  // Only the worker holding this sequence can publish for this stream.
  // Its successor stays asleep until the entire batch succeeds or we stop.
  for(size_t i = begin; i < end; ++i)
  {
    if(imageMsgs[i])
      imagePubs[i].publish(std::move(imageMsgs[i]));
  }

  auto publishInfo = [](const auto &publisher, const auto &calibration, const auto &opticalHeader,
                        bool rectifiedOnly = false) {
    if(!publisher->get_subscription_count())
      return;
    auto info = std::make_unique<sensor_msgs::msg::CameraInfo>(calibration);
    info->header = opticalHeader;
    if(rectifiedOnly)
      std::fill(info->d.begin(), info->d.end(), 0.0);
    publisher->publish(std::move(info));
  };
  if(begin < COLOR_HD)
  {
    publishInfo(infoIRPub, infoIR, irHeader);
    publishInfo(infoHDDepthPub, infoHD, rgbHeader, true);
    publishInfo(infoQHDDepthPub, infoQHD, rgbHeader, true);
  }
  else
  {
#ifdef KINECT_NATIVE_JPEG
    if(nativeColor)
      nativeColor->publish(native, rgbHeader);
#endif
    publishInfo(infoHDPub, infoHD, rgbHeader);
    publishInfo(infoQHDPub, infoQHD, rgbHeader);
  }

  {
    std::lock_guard lock(stateMutex);
    ++stream.published;
  }
  publicationChanged.notify_all();
}

const char *Kinect2Bridge::imageEncoding(const Image type)
{
  switch(type)
  {
  case IR_SD:
  case IR_SD_RECT:
    return sensor_msgs::image_encodings::MONO16;
  case DEPTH_SD:
  case DEPTH_SD_RECT:
  case DEPTH_HD:
  case DEPTH_QHD:
    return sensor_msgs::image_encodings::TYPE_16UC1;
  case VIRIDIS_SD:
  case VIRIDIS_SD_RECT:
  case VIRIDIS_HD:
  case VIRIDIS_QHD:
    return sensor_msgs::image_encodings::RGB8;
  case COLOR_SD_RECT:
  case COLOR_HD:
  case COLOR_HD_RECT:
  case COLOR_QHD:
  case COLOR_QHD_RECT:
    return sensor_msgs::image_encodings::BGR8;
  case MONO_HD:
  case MONO_HD_RECT:
  case MONO_QHD:
  case MONO_QHD_RECT:
    return sensor_msgs::image_encodings::MONO8;
  case COUNT:
    break;
  }
  throw std::invalid_argument("Invalid Kinect image type");
}

cv::Mat Kinect2Bridge::prepareImage(Image type, cv::Size size, sensor_msgs::msg::Image::UniquePtr &message)
{
  const int layout = type <= DEPTH_QHD ? CV_16UC1 : type < MONO_HD ? CV_8UC3 : CV_8UC1;
  const uint16_t one = 1;
  message = std::make_unique<sensor_msgs::msg::Image>();
  message->width = size.width;
  message->height = size.height;
  message->encoding = imageEncoding(type);
  message->is_bigendian = *reinterpret_cast<const uint8_t *>(&one) == 0;
  message->step = size.width * CV_ELEM_SIZE(layout);
  message->data.resize(message->height * message->step);
  return cv::Mat(size, layout, message->data.data(), message->step);
}

void Kinect2Bridge::finishImage(const cv::Mat &pixels, const std_msgs::msg::Header &header,
                                Image type, sensor_msgs::msg::Image::UniquePtr &message) const
{
  if(message && pixels.data == message->data.data() && pixels.step == message->step &&
     pixels.cols == static_cast<int>(message->width) && pixels.rows == static_cast<int>(message->height))
  {
    message->header = header;
    return;
  }
  auto copy = std::make_unique<sensor_msgs::msg::Image>();
  cv_bridge::CvImage(header, imageEncoding(type), pixels).toImageMsg(*copy);
  message = std::move(copy);
}

void Kinect2Bridge::publishStaticTF()
{
  setThreadName("TFPublisher");
  /* TODO
  tf::TransformBroadcaster broadcaster;
  tf::StampedTransform stColorOpt, stIrOpt;
  ros::Time now = std::chrono::steady_clock::now();

  tf::Matrix3x3 rot(rotation.at<double>(0, 0), rotation.at<double>(0, 1), rotation.at<double>(0, 2),
                    rotation.at<double>(1, 0), rotation.at<double>(1, 1), rotation.at<double>(1, 2),
                    rotation.at<double>(2, 0), rotation.at<double>(2, 1), rotation.at<double>(2, 2));

  tf::Quaternion qZero;
  qZero.setRPY(0, 0, 0);
  tf::Vector3 trans(translation.at<double>(0), translation.at<double>(1), translation.at<double>(2));
  tf::Vector3 vZero(0, 0, 0);
  tf::Transform tIr(rot, trans), tZero(qZero, vZero);

  stColorOpt = tf::StampedTransform(tZero, now, baseNameTF + K2_TF_LINK, baseNameTF + K2_TF_RGB_OPT_FRAME);
  stIrOpt = tf::StampedTransform(tIr, now, baseNameTF + K2_TF_RGB_OPT_FRAME, baseNameTF + K2_TF_IR_OPT_FRAME);

  for(; running && rclcpp::ok();)
  {
    now = std::chrono::steady_clock::now();
    stColorOpt.stamp_ = now;
    stIrOpt.stamp_ = now;

    broadcaster.sendTransform(stColorOpt);
    broadcaster.sendTransform(stIrOpt);

    std::this_thread::sleep_for(std::chrono::milliseconds(10));
  }
  */
}

void Kinect2Bridge::setThreadName(const std::string &name)
{
#if defined(__linux__)
  prctl(PR_SET_NAME, name.c_str());
#elif defined(__APPLE__)
  pthread_setname_np(name.c_str());
#endif
}
