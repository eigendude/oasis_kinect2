// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <CL/opencl.hpp>
#include <opencv2/core/mat.hpp>
#include <rclcpp/logger.hpp>

// Optional interface of the OpenCL registration backend. Select its context
// before initialization. Host initialization and registerDepth remain available.
class OpenCLRegistrationInput
{
public:
  virtual ~OpenCLRegistrationInput() = default;
  // Returns false when the configured registration device differs.
  virtual bool useContext(const cl::Context &context, const cl::Device &device, int deviceId) = 0;
  // Input is packed, mirrored uint16 depth in mm. ready signals completion of
  // the producer kernel. A caller-provided packed destination can receive
  // the result directly. Returns after all host pixels are ready.
  virtual bool registerBuffer(rclcpp::Logger &logger, const cl::Buffer &depth,
                              const cl::Event &ready, cv::Mat &registered) = 0;
};
