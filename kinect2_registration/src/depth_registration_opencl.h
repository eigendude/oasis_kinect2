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

#include <kinect2_registration/kinect2_registration.h>
#include <kinect2_registration/opencl_input.h>

class DepthRegistrationOpenCL : public DepthRegistration, public OpenCLRegistrationInput
{
private:
  struct OCLData;

  OCLData *data;

public:
  DepthRegistrationOpenCL();

  ~DepthRegistrationOpenCL();

  bool init(rclcpp::Logger& logger, const int deviceId);

  bool useContext(const cl::Context &context, const cl::Device &device, int deviceId) override;
  bool registerBuffer(rclcpp::Logger &logger, const cl::Buffer &depth,
                      const cl::Event &ready, cv::Mat &registered) override;
  bool registerDepth(rclcpp::Logger& logger, const cv::Mat &depth, cv::Mat &registered);

private:
  void generateOptions(std::string &options) const;

  bool readProgram(std::string &source) const;
};
