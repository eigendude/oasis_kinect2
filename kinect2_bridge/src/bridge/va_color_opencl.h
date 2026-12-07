// Copyright (C) 2026 Garrett Brown
// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <libfreenect2/config.h>
#if defined(LIBFREENECT2_WITH_VAAPI_SUPPORT) && __has_include(<libfreenect2/vaapi_frame.hpp>)
#define KINECT_VA_COLOR 1
#include <CL/opencl.hpp>
#include <CL/cl_va_api_media_sharing_intel.h>
#include <libfreenect2/vaapi_frame.hpp>
#include <map>

// All imports use the display's matched OpenCL device. A copy into independent
// packed device storage separates consumers from the decoder's bounded pool.
class VaColorOpenCL
{
public:
  using Resolve = decltype(&clGetExtensionFunctionAddressForPlatform);
  VaColorOpenCL(VADisplay display, const cl::Device &device,
                Resolve resolve = clGetExtensionFunctionAddressForPlatform, const cl::Context &shared = {});
  const cl::Context &context() const
  {
    return context_;
  }
  cl::Buffer copy(libfreenect2::VaapiSurfaceFrame &frame);

private:
  cl::Buffer copySurface(libfreenect2::VaapiSurfaceFrame &frame);
  bool available_ = true;
  VADisplay display_;
  cl::Context context_;
  cl::CommandQueue queue_;
  // The SDK allocates each pool slot once and keeps its ID until close.
  std::map<VASurfaceID, cl::Image2D> imported_;
  clCreateFromVA_APIMediaSurfaceINTEL_fn import_;
  clEnqueueAcquireVA_APIMediaSurfacesINTEL_fn acquire_;
  clEnqueueReleaseVA_APIMediaSurfacesINTEL_fn release_;
};
#endif
