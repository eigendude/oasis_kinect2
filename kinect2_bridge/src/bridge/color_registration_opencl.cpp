// SPDX-License-Identifier: Apache-2.0
#include "bridge/color_registration_opencl.h"
#include "bridge/opencl_checks.h"

#include <array>
#include <cstdint>
#include <numeric>
#include <stdexcept>
#include <vector>

namespace
{
constexpr size_t depthWidth = 512, depthHeight = 424, depthCount = depthWidth * depthHeight;
constexpr size_t colorCount = 1920 * 1080;
constexpr const char *kernels =
#include "color_registration.cl.inc"
;

struct Projection
{
  cl_int source, row;
  cl_float x;
};
static_assert(sizeof(Projection) == 12);
}

ColorRegistrationOpenCL::ColorRegistrationOpenCL(
    const cl::Context &context, const cl::Device &device, const libfreenect2::Registration &registration,
    const libfreenect2::Freenect2Device::IrCameraParams &ir, const libfreenect2::Freenect2Device::ColorCameraParams &color)
  : context(context), focalLength(color.fx), roundedCenter(color.cx + 0.5f), shift(color.shift_m)
{
  cl_int err;
  auto littleEndian = device.getInfo<CL_DEVICE_ENDIAN_LITTLE>(&err);
  checkCl(err, "Query color registration byte order");
  const uint16_t one = 1;
  if((littleEndian != 0) != (*reinterpret_cast<const uint8_t *>(&one) != 0))
    throw std::runtime_error("Color registration requires matching host and GPU byte order");

  program = cl::Program(context, std::string(kernels), false, &err);
  checkCl(err, "Create color registration program");
  err = program.build({device}, "-cl-std=CL1.2");
  if(err != CL_SUCCESS)
    throw std::runtime_error("Build color registration kernels: " + program.getBuildInfo<CL_PROGRAM_BUILD_LOG>(device));

  // Transform pixel indices through the SDK itself. Zero is its out-of-
  // bounds depth value, so valid indices are encoded starting at one.
  libfreenect2::Frame indices(depthWidth, depthHeight, 4), undistorted(depthWidth, depthHeight, 4);
  auto *input = reinterpret_cast<float *>(indices.data);
  std::iota(input, input + depthCount, 1.0f);
  registration.undistortDepth(&indices, &undistorted);
  const auto *source = reinterpret_cast<const float *>(undistorted.data);

  // The SDK point API returns Y directly. For X its public result already
  // includes a rounded principal point addition and focal length multiply.
  // Keep the normalized factory polynomial so depth-dependent registration
  // retains the SDK's subpixel precision before that projection.
  const std::array<float, 10> coefficients{
    color.mx_x3y0, color.mx_x0y3, color.mx_x2y1, color.mx_x1y2, color.mx_x2y0,
    color.mx_x0y2, color.mx_x1y1, color.mx_x1y0, color.mx_x0y1, color.mx_x0y0};
  constexpr float depthUnit = 0.01f, colorUnit = 0.002199f;
  std::vector<Projection> projections(depthCount);
  for(size_t i = 0; i < depthCount; ++i)
  {
    const int x = i % depthWidth, y = i / depthWidth;
    const float u = (x - ir.cx) * depthUnit, v = (y - ir.cy) * depthUnit;
    const std::array<float, 10> basis{u*u*u, v*v*v, u*u*v, v*v*u, u*u, v*v, u*v, u, v, 1};
    const float wx = std::inner_product(basis.begin(), basis.end(), coefficients.begin(), 0.0f);
    float unusedX, colorY;
    registration.apply(x, y, 1000.0f, unusedX, colorY);
    projections[i] = {static_cast<int>(source[i]) - 1, static_cast<int>(colorY + 0.5f) * 1920,
                      wx / (color.fx * colorUnit) - color.shift_m / color.shift_d};
  }
  mapping = cl::Buffer(context, CL_MEM_READ_ONLY | CL_MEM_COPY_HOST_PTR,
                       depthCount * sizeof(Projection), projections.data(), &err);
  checkCl(err, "Upload color registration factory mapping");
}

cl::Buffer ColorRegistrationOpenCL::apply(const cl::CommandQueue &queue, const cl::Buffer &rgba,
                                           const cl::Buffer &depth) const
{
  cl_int err;
  cl::Buffer offsets(context, CL_MEM_READ_WRITE, depthCount * sizeof(cl_int), nullptr, &err);
  checkCl(err, "Allocate color registration offsets");
  cl::Buffer nearest(context, CL_MEM_READ_WRITE, colorCount * sizeof(cl_uint), nullptr, &err);
  checkCl(err, "Allocate color registration occlusion map");
  cl::Buffer output(context, CL_MEM_READ_WRITE, depthCount * sizeof(cl_uchar4), nullptr, &err);
  checkCl(err, "Allocate registered color");
  cl::Kernel clear(program, "clear_nearest", &err);
  checkCl(err, "Create occlusion map initialization kernel");
  checkCl(clear.setArg(0, nearest), "Bind initial occlusion map");
  checkCl(queue.enqueueNDRangeKernel(clear, cl::NullRange, cl::NDRange(colorCount)), "Clear color occlusion map");

  cl::Kernel project(program, "project", &err);
  checkCl(err, "Create color projection kernel");
  checkCl(project.setArg(0, mapping), "Bind color projection calibration");
  checkCl(project.setArg(1, depth), "Bind color projection depth");
  checkCl(project.setArg(2, shift), "Bind disparity shift");
  checkCl(project.setArg(3, focalLength), "Bind color focal length");
  checkCl(project.setArg(4, roundedCenter), "Bind color principal point");
  checkCl(project.setArg(5, offsets), "Bind projected indices");
  checkCl(project.setArg(6, nearest), "Bind projected depth minima");
  checkCl(queue.enqueueNDRangeKernel(project, cl::NullRange, cl::NDRange(depthCount)), "Run color projection");

  cl::Kernel gather(program, "gather", &err);
  checkCl(err, "Create color visibility kernel");
  checkCl(gather.setArg(0, mapping), "Bind visibility calibration");
  checkCl(gather.setArg(1, depth), "Bind visibility depth");
  checkCl(gather.setArg(2, rgba), "Bind visibility source");
  checkCl(gather.setArg(3, offsets), "Bind visibility offsets");
  checkCl(gather.setArg(4, nearest), "Bind visibility minima");
  checkCl(gather.setArg(5, output), "Bind visibility output");
  checkCl(queue.enqueueNDRangeKernel(gather, cl::NullRange, cl::NDRange(depthCount)), "Run color visibility filter");
  return output;
}
