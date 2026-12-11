// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <CL/opencl.hpp>
#include <opencv2/core/mat.hpp>

#include <mutex>

class ImageTransformsOpenCL
{
public:
  enum class View { Native, HalfArea, RectifiedHD, RectifiedQHD, SensorNative };

  ImageTransformsOpenCL(int deviceIndex, const cv::Mat &hdXY, const cv::Mat &hdFrac,
                        const cv::Mat &qhdXY, const cv::Mat &qhdFrac,
                        const cv::Mat &irXY, const cv::Mat &irFrac);
  ImageTransformsOpenCL(const cl::Device &device, const cl::Context &context,
                        const cv::Mat &hdXY, const cv::Mat &hdFrac, const cv::Mat &qhdXY,
                        const cv::Mat &qhdFrac, const cv::Mat &irXY, const cv::Mat &irFrac);
  static cl::Device selectGpu(int deviceIndex);
  cl::Buffer upload(const cv::Mat &input) const;
  cl::CommandQueue makeQueue() const;
  const cl::Device &device() const { return device_; }
  const cl::Context &context() const { return context_; }

  // Source uses the SDK's unmirrored RGBA/BGRA layout. Null outputs skip
  // allocation and readback; an image and its mono view share one sample.
  void color(const cl::CommandQueue &queue, const cl::Buffer &input, bool rgbx, cv::Size source,
             View view, cv::Mat *bgr, cv::Mat *mono) const;
  // Float intensity/depth inputs share the saturating, mirrored conversion.
  // Rectified depth uses nearest-neighbor sampling; IR uses bilinear sampling.
  void scalar(const cl::CommandQueue &queue, const cl::Buffer &input, bool depth,
              cv::Mat *raw, cv::Mat *rectified, cl::Buffer *prepared = nullptr,
              cl::Event *ready = nullptr, cv::Mat *rawViridis = nullptr,
              cv::Mat *rectifiedViridis = nullptr) const;

private:
  struct Map { cl::Buffer xy, fractions; cv::Size size; };
  Map makeMap(const cv::Mat &xy, const cv::Mat &fractions) const;
  cl::Device device_;
  cl::Context context_;
  cl::Program program_;
  Map hd_, qhd_, ir_;
  cl::Buffer depthNearest_;
  mutable std::once_flag initViridis_;
  mutable cl::Buffer viridisTable_;
};
