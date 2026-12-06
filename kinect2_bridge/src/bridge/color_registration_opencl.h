// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <CL/opencl.hpp>
#include <libfreenect2/registration.h>

class ColorRegistrationOpenCL
{
public:
  ColorRegistrationOpenCL(const cl::Context &context, const cl::Device &device,
                          const libfreenect2::Registration &registration,
                          const libfreenect2::Freenect2Device::IrCameraParams &ir,
                          const libfreenect2::Freenect2Device::ColorCameraParams &color);

  // Enqueues on the caller's in-order queue. Output retains all four RGBX/BGRX
  // bytes in native SDK orientation, in an independently owned 512x424 buffer.
  cl::Buffer apply(const cl::CommandQueue &queue, const cl::Buffer &rgba, const cl::Buffer &depth) const;

private:
  cl::Context context;
  cl::Program program;
  cl::Buffer mapping;
  float focalLength, roundedCenter, shift;
};
