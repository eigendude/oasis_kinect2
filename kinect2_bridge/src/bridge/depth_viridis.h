// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <opencv2/core/mat.hpp>

// Packed RGB triplets indexed by the original unsigned depth in millimetres.
const cv::Mat &depthViridisTable();
void renderDepthViridis(const cv::Mat &depth, cv::Mat &rgb);
