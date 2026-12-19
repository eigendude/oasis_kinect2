# OASIS Kinect2 for ROS 2

OASIS uses the Kinect v2 RGB, infrared and depth cameras in its
perception pipeline. All 16 base image feeds are available through ROS 2
`image_transport`, covering color, monochrome, depth and infrared across
HD, QHD and SD. The bridge publishes 15 feeds, and the OASIS perception
downscaler adds the 640×360 SD color feed. The bridge can also publish
four Viridis depth previews and a sensor-native HD color feed.

This repository derives from the University of Bremen Institute for
Artificial Intelligence Kinect2 driver. The original project documents the
sensor setup, calibration workflow and citations. [IAI Kinect2](https://github.com/code-iai/iai_kinect2)

The bridge uses the `eigendude/libfreenect2` fork.
[libfreenect2 fork](https://github.com/eigendude/libfreenect2)

OASIS manages the Kinect SDK, the ROS image transport plugins and this driver
in its dependency workspace. Its manifest pins a tested Kinect revision.
The [local review instructions](#review-an-unpublished-bridge) show how to
build and test unpublished changes in a merged overlay.
[OASIS dependency manifest](https://github.com/eigendude/OASIS/blob/main3/oasis_tooling/config/depends.repos)

## Live capture

The live grid shows the 16 OASIS views, including SD registered color and
Viridis previews of HD and QHD registered depth, SD depth, and rectified
SD depth.

![Live Kinect v2 grid with HD, QHD and SD color, monochrome, Viridis depth and infrared views](docs/kinect2-live-topics.png)

## Image and CameraInfo topics

The bridge decodes libfreenect2 color and IR/depth frames, produces
calibrated views, and publishes each requested image through ROS 2
image_transport. The node namespace and the `base_name` parameter
determine the topic prefix. The standalone default is `/kinect2/`.
The namespaced examples below use `/oasis/kinect2/`.

All 16 base image feeds support raw and encoded transport in the OASIS
configuration. Subscribe to the base topic and select the transport shown
in the last column to receive the encoded stream. Numerical depth uses
16-bit `compressedDepth` PNG, infrared uses 16-bit `compressed` PNG,
and color and monochrome use `compressed` JPEG.

| Base image | Producer | Size | Encoding | CameraInfo | Encoded transport |
| --- | --- | --- | --- | --- | --- |
| `hd/image_color` | Bridge | 1920×1080 | `bgr8` | `hd/camera_info` | `compressed` JPEG |
| `hd/image_color_rect` | Bridge | 1920×1080 | `bgr8` | `hd/camera_info` | `compressed` JPEG |
| `hd/image_depth_rect` | Bridge | 1920×1080 | `16UC1` | `hd/depth_camera_info` | `compressedDepth` PNG |
| `hd/image_mono` | Bridge | 1920×1080 | `mono8` | `hd/camera_info` | `compressed` JPEG |
| `hd/image_mono_rect` | Bridge | 1920×1080 | `mono8` | `hd/camera_info` | `compressed` JPEG |
| `qhd/image_color` | Bridge | 960×540 | `bgr8` | `qhd/camera_info` | `compressed` JPEG |
| `qhd/image_color_rect` | Bridge | 960×540 | `bgr8` | `qhd/camera_info` | `compressed` JPEG |
| `qhd/image_depth_rect` | Bridge | 960×540 | `16UC1` | `qhd/depth_camera_info` | `compressedDepth` PNG |
| `qhd/image_mono` | Bridge | 960×540 | `mono8` | `qhd/camera_info` | `compressed` JPEG |
| `qhd/image_mono_rect` | Bridge | 960×540 | `mono8` | `qhd/camera_info` | `compressed` JPEG |
| `sd/image_color` | OASIS downscaler | 640×360 | `bgr8` | `sd/color_camera_info` | `compressed` JPEG |
| `sd/image_color_rect` | Bridge | 512×424 | `bgr8` | `sd/camera_info` | `compressed` JPEG |
| `sd/image_depth` | Bridge | 512×424 | `16UC1` | `sd/camera_info` | `compressedDepth` PNG |
| `sd/image_depth_rect` | Bridge | 512×424 | `16UC1` | `sd/camera_info` | `compressedDepth` PNG |
| `sd/image_ir` | Bridge | 512×424 | `mono16` | `sd/camera_info` | `compressed` PNG |
| `sd/image_ir_rect` | Bridge | 512×424 | `mono16` | `sd/camera_info` | `compressed` PNG |

Depth pixels are unsigned 16-bit millimetres. Zero means invalid or missing
depth. IR pixels represent unsigned 16-bit intensity. Preserve these values
when decoding. Monochrome color-camera views use `mono8`.

Set the startup parameter `publish_viridis:=true` to advertise four `bgr8`
depth previews over `raw` or `compressed` transport.

| Preview topic | CameraInfo |
| --- | --- |
| `hd/image_depth_rect_viridis` | `hd/depth_camera_info` |
| `qhd/image_depth_rect_viridis` | `qhd/depth_camera_info` |
| `sd/image_depth_viridis` | `sd/camera_info` |
| `sd/image_depth_rect_viridis` | `sd/camera_info` |

Each preview shares its numerical depth feed's size, timestamp, optical
frame and CameraInfo. It maps millimetres linearly onto OpenCV's 256
Viridis colors through 4.5 m, with the zero bin black and longer ranges
clamped to the final color. A preview activates whenever it has a
subscriber, including when its numerical depth feed is idle.

The bridge reads calibration from `<calib_path>/<serial>/` and falls back
to the device's camera parameters. The factory RGB fallback has zero
distortion. In that configuration the HD rectification map is an identity
map. QHD rectification uses the half-resolution target intrinsics. Subpixel
resampling can differ from the separate area-resize path.

The optical frame prefix comes from `base_name_tf` (default `kinect2`).
RGB, monochrome and HD/QHD registered depth use `<prefix>_rgb_optical_frame`.
All 512×424 outputs use `<prefix>_ir_optical_frame`. The bridge stamps each
SDK frame set with the host's ROS clock when it acquires it. Raw depth,
IR, registered depth and their metadata share the depth acquisition stamp.
The 512×424 color registration combines the latest available RGB pixels with
that depth frame. HD and QHD color/mono and the downscaled 640×360 RGB view
carry the RGB acquisition stamp. Match each image and its CameraInfo by exact
stamp. RGB and depth frame sets arrive independently.

The registered-depth CameraInfo topics carry the target RGB projection and
zero distortion for the rectified output. A metadata-only subscription
starts the relevant sensor stream and skips image calculations. Shared
`sd/camera_info` describes the bridge's 512×424 camera. For a camera
subscriber on `sd/image_color`, remap its automatically derived
`sd/camera_info` to `sd/color_camera_info`. For HD/QHD registered depth,
remap its derived `camera_info` to the corresponding `depth_camera_info`.
Scope those remaps to the subscriber that needs them. A node consuming
multiple geometries can subscribe to each metadata topic explicitly.

## Sensor-native HD color

Set the startup parameter `publish_native_color:=true` to advertise
`hd_native/image_color` and `hd_native/camera_info`. This option requires
libfreenect2's color packet listener and image_transport's JPEG suppliers.
The default is false.

The native image uses the Kinect JPEG's original 1920×1080 pixel order.
Its leftmost column corresponds to the rightmost column of `hd/image_color`.
The compressed JPEG transport forwards the original bytes, including the
camera's quantization tables. The JPEG quality setting applies only when a
plugin encodes pixels. Native raw subscribers receive unmirrored `bgr8`.
Raw, PNG, and legacy color views of one acquisition share one SDK decode.
During subscription or transport-format changes, a reader begins receiving
its representation when acquisition has seen its demand.

The native CameraInfo describes the factory color model that libfreenect2
uses to index the unflipped color buffer. It uses the sensor's RGB focal
lengths and principal point, and reports the SDK model's zero distortion.
The image and calibration share the `<prefix>_rgb_native_optical_frame`
identifier and the legacy color acquisition stamp. A calibration recorded
on the mirrored bridge image stays associated with the mirrored outputs.
No rigid transform between the two pixel orientations is assumed.

## Hardware verification

A live Kinect v2 test received frames from all 16 base image topics
individually and during a simultaneous capture. Four same-stamp comparisons
per numerical feed matched raw pixels byte-for-byte after transport
decoding, covering all four depth outputs and both IR outputs. Unloading
the live component released the USB device while its neighboring component
continued running. Reloading it in the same container process resumed frames.

## Component launch

OASIS loads `kinect2_bridge::Kinect2BridgeComponent` in a camera
container. The `oasis_perception::ImageDownscalerComponent` runs in a
separate perception container and subscribes to the QHD raw color image and
its matching calibration.

OASIS selects an available Intel OpenCL GPU when the installed libfreenect2
supports it. GPU registration additionally requires `kinect2_registration`
version 0.0.2 or newer, which returns frame-owned output for each resolution.
With an eligible decoder and an older registration package it uses CPU
registration. Without an eligible OpenCL decoder it selects CPU for both.

Inspect the live component and topic endpoints from the configured OASIS
ROS environment.

```sh
ros2 component list
ros2 topic info -v /oasis/kinect2/qhd/image_color
ros2 topic info -v /oasis/kinect2/sd/color_camera_info
```

The diagnostic CLI uses the same bridge implementation. Only one instance
can own the USB device. Run the CLI when the sensor is free.

```sh
ros2 run kinect2_bridge kinect2_bridge --ros-args -r __ns:=/oasis -p base_name:=kinect2
```

### GPU image processing

The bridge runs its image kernels on the selected OpenCL decoder device.
When only registration selects OpenCL, it uses the registration device
index. The startup log identifies the GPU.
RGB and monochrome views share a sampling pass for each requested geometry.
The kernels mirror and pack color, resize QHD, rectify using the active
calibration maps, convert IR and depth to 16-bit samples, and register the
latest color into depth geometry using the factory projection and occlusion
filter. Metadata-only demand skips image uploads and kernel launches.

On an Intel VA display that matches the selected OpenCL device, the JPEG
decoder can produce a frame-owned ARGB VPP surface. The bridge imports its
bounded surface slots through Intel VA media sharing. It copies packed
BGRA bytes into an independent device buffer and waits for release before
returning the slot. Color transforms read this buffer and download their
requested outputs. The native raw output reads directly into its ROS
message. JPEG-only demand skips the decoder and the surface path.

The host BGRX path remains available when surface output or import fails.
It uploads the requested host input once per acquisition. A failed release
quarantines the affected slot and stops the bridge.

On a compatible OpenCL depth pipeline, the bridge and both registration
backends select the decoder context. The bridge waits for the SDK's
per-capture event and retains each frame until its GPU consumers finish.
One kernel converts and mirrors float depth to uint16 millimetres and
shares the resulting buffer and completion event with both registrations.
Registered-only demand reads back the registered results. A CPU or
separately selected registration device uses the host input path. The RGB
and IR/depth streams each keep an in-order command queue. The first
completed RGB, scalar and SD registered-color readbacks are logged.

Requested GPU outputs use packed, frame-owned ROS message storage for the
final readback. For example, an HD color image avoids a 6,220,800-byte
host copy before image_transport. Each acquisition owns its message until
ordered publication. CPU transforms and backends that return a separate
or padded view are copied into the message with their actual row stride.

A CPU configuration runs the existing OpenCV and SDK transforms. If the
image GPU context or its kernels cannot initialize, the startup log gives
the reason for choosing CPU. An error on an active GPU worker follows the
bridge's normal failure cleanup.

### Sensor settings

Use `sensor` to select a Kinect by serial number. An empty value selects
the default device. `min_depth` and `max_depth` configure the decoder in
metres (defaults 0.1 and 12.0). `bilateral_filter` and `edge_aware_filter`
are enabled by default. These settings act before transport encoding.

`worker_threads` defaults to four. `fps_limit` sets a positive frame-rate
limit, and its default is -1. `publish_tf` defaults to false. The camera
serial is printed at startup and identifies the calibration subdirectory.
The upstream bridge maintainer is Thiemo Wiedemeyer at the University of
Bremen. [Original driver and calibration instructions](https://github.com/code-iai/iai_kinect2)

## Transport and parameter migration

Image publishers use reliable, volatile QoS with keep-last depth
`queue_size` (default 2). SDK color frames arrive decoded as BGRX or RGBX.
The bridge converts demanded images and passes an owning message to
image_transport. Each plugin runs when it has a subscriber. The
`<image>.enable_pub_plugins` parameter accepts a subset of the supported
plugins for that feed, such as `image_transport/raw` and
`image_transport/compressed`.

For depth, migrate legacy `<image>/compressed` TIFF consumers to
`<image>` with the `compressedDepth` transport. Its wire payload includes a
transport header. Use the compressedDepth subscriber to decode it. For IR,
use `compressed` on the same base topic and leave the subscriber's decode
mode at its default, `unchanged`, to retain all 16 bits. The driver fixes
IR compression to PNG and sets the depth plugin's filter maximum to
65.535 metres, the entire unsigned 16-bit millimetre range. Namespaced
Lyrical publishers require the upstream image_transport_plugins fix
`fd3ce11` or equivalent. Before this fix, the 6.2.6 codecs read a
leading-dot parameter, allowing default JPEG or a 10-metre depth cutoff
to override the intended signal. The bridge checks for the codec's own
parameters at startup and reports a missing or incompatible plugin.
The bridge retires `use_png` and handwritten TIFF publication.

`jpeg_quality` (1–100, default 90) and `png_level` (0–9, default 1)
supply startup defaults for each bridge publisher. The standard per-image
plugin parameters take precedence, for example
`kinect2.hd.image_color.compressed.jpeg_quality`. Limit image remaps to
names within the node namespace when using namespaced components. Lyrical
image_transport derives parameter names by removing a namespace-length
prefix from the resolved image path.

The repository's `kinect2_viewer` and `kinect2_calibration` directories
contain historical ROS 1 sources and have `COLCON_IGNORE` markers. Their
old compressed-depth topic and exact RGB/depth synchronization assumptions
need the transport and acquisition mappings above when ported to ROS 2.

## Review an unpublished bridge

Use the libfreenect2 fork with the OASIS-managed calibration, registration
and transport dependencies. Keep the deployed Kinect pin in the OASIS
manifest while reviewing local commits. From an OASIS ROS shell with the
merged dependency install sourced, run these commands in Bash from the root
of this checkout to build a separate merged overlay.

```bash
source_dir="$(pwd -P)"
review_dir="$(mktemp -d)"
cd "$review_dir"
colcon build --merge-install --base-paths "$source_dir" \
  --packages-select kinect2_registration kinect2_bridge --cmake-args -DBUILD_TESTING=ON
. install/local_setup.bash
colcon test --merge-install --base-paths "$source_dir" \
  --packages-select kinect2_registration kinect2_bridge
colcon test-result --verbose
ros2 pkg prefix kinect2_bridge
```

Confirm the component container inherits this overlay before loading the
bridge. On Linux, check the container PID's `/proc/<pid>/maps` for the
loaded bridge component, registration, OpenCL runtime and transport plugins.
For a static libfreenect2 build, check the bridge's CMake link command
for `libfreenect2.a`. Check the SDK startup log to verify which device
it selected.
