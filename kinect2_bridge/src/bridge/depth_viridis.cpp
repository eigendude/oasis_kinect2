// SPDX-License-Identifier: Apache-2.0
#include "depth_viridis.h"

#include <opencv2/imgproc.hpp>

#include <cstdint>
#include <numeric>

namespace
{
constexpr double whitePointMm = 4500.0;
}

const cv::Mat &depthViridisTable()
{
  static const cv::Mat table = [] {
    cv::Mat millimetres(256, 256, CV_16UC1), bins, bgr;
    std::iota(millimetres.begin<uint16_t>(), millimetres.end<uint16_t>(), 0);
    cv::convertScaleAbs(millimetres, bins, 255.0 / whitePointMm);
    cv::applyColorMap(bins, bgr, cv::COLORMAP_VIRIDIS);
    bgr.setTo(cv::Scalar::all(0), bins == 0);
    return bgr;
  }();
  return table;
}

void renderDepthViridis(const cv::Mat &depth, cv::Mat &bgr)
{
  const auto *colors = depthViridisTable().ptr<cv::Vec3b>();
  bgr.create(depth.size(), CV_8UC3);
  for(int y = 0; y < depth.rows; ++y)
  {
    const auto *input = depth.ptr<uint16_t>(y);
    auto *output = bgr.ptr<cv::Vec3b>(y);
    for(int x = 0; x < depth.cols; ++x)
      output[x] = colors[input[x]];
  }
}
