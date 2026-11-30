# ROS 2 driver: VL53L9 point cloud in RViz2

`vl53l9_ros` reads the `#F,...` frame lines that the ESP32-S3 firmware prints on its
USB-Serial/JTAG port, projects every zone to 3D, and publishes:

| Topic | Type | Notes |
|---|---|---|
| `/vl53l9/points` | `sensor_msgs/PointCloud2` | organized 54x42, fields `x y z range` (float32, m), NaN = no target |
| `/vl53l9/depth` | `sensor_msgs/Image` | `32FC1`, range in metres |
| `/vl53l9/temperature` | `sensor_msgs/Temperature` | sensor die temperature |

TF: `base_link -> vl53l9_link` (identity, edit in the launch file for the real mount)
and `vl53l9_link -> vl53l9_optical_frame` (standard optical rotation). Points are
published in `vl53l9_optical_frame` (x right, y down, z forward).

Tested with ROS 2 Jazzy on Ubuntu 24.04. Needs `python3-serial` and `python3-numpy`
(both already present with `ros-jazzy-desktop`).

## Build

```sh
cd ros2
source /opt/ros/jazzy/setup.bash
colcon build --symlink-install
```

## Run

Close `idf.py monitor` and `tools/view_frames.py` first: only one program can open the port.

```sh
source ros2/install/setup.bash
ros2 launch vl53l9_ros vl53l9.launch.py                    # driver + TF + RViz2
ros2 launch vl53l9_ros vl53l9.launch.py port:=/dev/ttyACM1 rviz:=false
ros2 launch vl53l9_ros vl53l9.launch.py replay_file:=$PWD/run.txt   # log from view_frames.py --log
```

Parameters are in `src/vl53l9_ros/config/vl53l9.yaml` (FOV 55 x 42 deg, range limits,
`flip_vertical` / `flip_horizontal` if the cloud appears mirrored, `organized`).

## Plane fit in a pixel region

Two independent fitters run, each on one half of the image: `vl53l9_plane_1` (green, left
half, cols 0..26) and `vl53l9_plane_2` (orange, right half, cols 27..53). Each fits a plane with
RANSAC plus a least-squares refinement. Parameters: `config/plane_fit.yaml`.

**Validity volume (not set by hand).** For each fitter it is the viewing frustum of its pixel
ROI (sensor FOV 55 x 42 deg) cut to the global x range `x_min_m .. x_max_m` (default
0.3 .. 1.5 m, x = forward in `vl53l9_link`). Only ROI points inside it are used for the fit. RViz
shows it as a transparent truncated pyramid in the plane's colour.

| Topic (plane 1; plane 2 under `/vl53l9_plane_2/`) | Type | Notes |
|---|---|---|
| `/vl53l9_plane_1/markers` | `visualization_msgs/MarkerArray` | plane patch, yellow normal, validity volume |
| `/vl53l9_plane_1/roi_points` | `sensor_msgs/PointCloud2` | ROI points, `state` 2 inlier / 1 outlier / 0 outside x range, `rgb` (plane colour / red / grey) |
| `/vl53l9_plane_1/mean_x` | `std_msgs/Float64` | mean x of the plane inliers in `x_frame`, m |
| `/vl53l9_plane_1/plane` | `geometry_msgs/PoseStamped` | origin = inlier centroid, z axis = plane normal |
| `/vl53l9_plane_1/coefficients` | `std_msgs/Float64MultiArray` | `[a, b, c, d, rms_m, inlier_ratio]`, `ax + by + cz + d = 0` |
| `/vl53l9_plane_1/stats` | `std_msgs/String` | JSON with all values |
| `/vl53l9_planes/mean_x_offset` | `std_msgs/Float64` | `mean_x(plane 2) - mean_x(plane 1)`, NaN while a plane is missing |
| `/vl53l9_planes/axis_angle_deg` | `std_msgs/Float64` | axis offset θ = angle between the two plane normals, deg, NaN while a plane is missing |
| `/vl53l9_plane_1/axis_cut_x` | `std_msgs/Float64` | x where the plane crosses the x axis of `x_frame` (sensor axis), m; NaN if no plane |
| `/vl53l9_planes/axis_cut_offset` | `std_msgs/Float64` | `cut_x(plane 2) - cut_x(plane 1)`, m |
| `/vl53l9_plane_1/section_x0` | `std_msgs/Float64` | x at z = 0 of the line where the plane cuts the x-z plane of `x_frame` at y = `section_y_m`, m |
| `/vl53l9_planes/section_offset` | `std_msgs/Float64` | `x0(plane 2) - x0(plane 1)` of the x-z section lines, m |
| `/vl53l9_planes/section_angle_deg` | `std_msgs/Float64` | angle between the two x-z section lines (signed, plane 2 - plane 1), deg |
| `/vl53l9_planes/section_dx_min`, `/vl53l9_planes/section_dx_max` | `std_msgs/Float64` | min / max of x(plane 2) - x(plane 1) between the two x-z section lines, evaluated at every pixel row in the shared row range max(row_min) .. min(row_max); m |

The stats window ("VL53L9 plane fit") shows only the two major results, the mean x offset in mm
and the axis offset θ in degrees; per-plane values are behind "Show details".

Change things live:

```sh
ros2 param set /vl53l9_plane_1 x_max_m 2.0      # x range is per node; set it on both
ros2 param set /vl53l9_plane_2 x_max_m 2.0
ros2 param set /vl53l9_plane_2 roi_row_min 10
```

"tilt" is the angle between the plane normal and the sensor's viewing axis.

## Projection

Zone `(i, j)` gets the ray through the centre of its cell in an angular grid:
`x = tan((i + 0.5)/W - 0.5) * FOV_h`, `y = tan((j + 0.5)/H - 0.5) * FOV_v`, `z = 1`, normalised,
times the zone distance (`radial_distance: true`). The firmware value is ST's raw distance
before per-zone calibration, so expect a few cm of error and some lens distortion at the edges.

## Firmware notes

The node works with the existing serial stream format; nothing ROS-specific runs on the ESP.
Firmware changes made for higher frame rates:

- `sdkconfig.defaults`: USB-Serial/JTAG is now the primary console. Before, every hex frame
  (~9 KB) was also written to UART0 at 115200 baud, which capped the stream at ~1 fps.
- `main.c`: every 10 frames it logs `timing/frame [ms]: wait / i2c read / ack / emit`, which
  the node forwards to the ROS log, so you can see where the frame time goes.

The LUMI V0.4 PCB (VL53L9 on I2C0 GPIO8/9, XSHUT 16, AP_CLK 41) runs the MVP firmware with
`APP_VL53L9_ONLY 1` instead; it prints the same `#F` lines, so the node works unchanged.
