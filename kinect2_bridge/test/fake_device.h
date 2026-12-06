// SPDX-License-Identifier: Apache-2.0
#pragma once

#include <libfreenect2/libfreenect2.hpp>

#include <functional>
#include <stdexcept>

struct DeviceState
{
  libfreenect2::FrameListener *colorListener = nullptr, *depthListener = nullptr;
  bool startOK = true, paramsOK = true;
  bool color = false, depth = false;
  int starts = 0, stops = 0, closes = 0, destroyed = 0;
  std::function<bool()> onStartStreams;
  std::function<void()> onDestroy;
};

// Only the USB device is replaced. The bridge installs real SDK listeners,
// acquires/releases real SDK frames, and uses the normal ROS publishers.
class FakeDevice : public libfreenect2::Freenect2Device
{
public:
  explicit FakeDevice(DeviceState &state) : state(state) {}
  ~FakeDevice() override
  {
    ++state.destroyed;
    if(state.onDestroy)
      state.onDestroy();
  }

  bool start() override { return state.startOK; }
  bool startStreams(bool color, bool depth) override
  {
    ++state.starts;
    state.color = color;
    state.depth = depth;
    return !state.onStartStreams || state.onStartStreams();
  }
  bool stop() override
  {
    ++state.stops;
    state.color = state.depth = false;
    return true;
  }
  bool close() override { ++state.closes; return true; }
  void setColorFrameListener(libfreenect2::FrameListener *listener) override { state.colorListener = listener; }
  void setIrAndDepthFrameListener(libfreenect2::FrameListener *listener) override { state.depthListener = listener; }
  std::string getSerialNumber() override { return "test"; }
  std::string getFirmwareVersion() override { return "test"; }
  ColorCameraParams getColorCameraParams() override
  {
    if(!state.paramsOK)
      throw std::runtime_error("Interrupted during sensor initialization");
    ColorCameraParams params{};
    params.fx = params.fy = 1000;
    params.cx = 960;
    params.cy = 540;
    params.shift_d = 1;
    return params;
  }
  IrCameraParams getIrCameraParams() override
  {
    IrCameraParams params{};
    params.fx = params.fy = 365;
    params.cx = 256;
    params.cy = 212;
    return params;
  }
  void setColorCameraParams(const ColorCameraParams &) override {}
  void setIrCameraParams(const IrCameraParams &) override {}
  void setConfiguration(const Config &) override {}
  void setColorAutoExposure(float) override {}
  void setColorSemiAutoExposure(float) override {}
  void setColorManualExposure(float, float) override {}
  void setColorSetting(libfreenect2::ColorSettingCommandType, uint32_t) override {}
  void setColorSetting(libfreenect2::ColorSettingCommandType, float) override {}
  uint32_t getColorSetting(libfreenect2::ColorSettingCommandType) override { return 0; }
  float getColorSettingFloat(libfreenect2::ColorSettingCommandType) override { return 0; }
  void setLedStatus(libfreenect2::LedSettings) override {}

private:
  DeviceState &state;
};
