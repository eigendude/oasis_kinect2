# OASIS Kinect2 for ROS 2

OASIS uses the Kinect v2 RGB, infrared and depth cameras in its
perception pipeline. The ROS 2 bridge supplies 15 image feeds. The OASIS
perception downscaler supplies a sixteenth feed, the 640×360 color view.
See the [bridge guide](kinect2_bridge/README.md) for topics, transports,
camera calibration, timestamps and component launch.

This repository derives from the University of Bremen Institute for
Artificial Intelligence Kinect2 driver. The original project documents the
sensor setup, calibration workflow and citations. [IAI Kinect2](https://github.com/code-iai/iai_kinect2)

OASIS manages libfreenect2, the ROS image transport plugins and this driver
in its dependency workspace. Its manifest pins a tested Kinect revision.
To review unpublished changes, build a local merged overlay above that
workspace. The bridge guide includes build and test commands.
[OASIS dependency manifest](https://github.com/eigendude/OASIS/blob/main3/oasis_tooling/config/depends.repos)
