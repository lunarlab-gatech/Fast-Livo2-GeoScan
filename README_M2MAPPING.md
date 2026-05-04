# Running FAST-LIVO2 for M2Mapping

This guide covers running FAST-LIVO2 to record the rosbag M2Mapping needs for training.

## Pipeline

M2Mapping cannot consume raw sensor bags directly. You first run FAST-LIVO2 on
the raw bag and record its outputs (`/aft_mapped_to_init`, `/origin_img`,
`/cloud_registered_body`) into a new bag — that is what M2Mapping trains on.

```
raw_bag.bag  ──►  FAST-LIVO2  ──►  m2mapping_*.bag  ──►  M2Mapping training
(lidar+IMU+cam)                    (poses+img+cloud)
```

## Prerequisites

- Workspace built (`bash /usr/local/bin/build_all.sh`)
- A raw rosbag containing your sensor topics

## Configuration (Mid-360 + RealSense color)

Three files drive the run:

| File | What to edit |
| --- | --- |
| `config/avia_realsense.yaml` | LiDAR/IMU topics, IMU↔LiDAR & LiDAR↔Cam extrinsics, scan_line, blind |
| `config/camera_realsense.yaml` | Camera intrinsics, distortion, image size, model (pinhole / equidistant) |
| `launch/mapping_avia_realsense.launch` | Wires the two configs together |

For a different camera/LiDAR rig, copy these three files and edit the topic names + calibration. The Avia path also handles Mid-360 (same `livox_ros_driver2/CustomMsg` format) — set `lidar_type: 1`, `scan_line: 4`, and use the Mid-360 factory IMU offset.

## Run

Four terminals, each sourcing `/root/catkin_ws/devel/setup.bash`:

```bash
# T1 — ROS master
roscore

# T2 — FAST-LIVO2 (with RVIZ)
roslaunch fast_livo mapping_avia_realsense.launch

# T3 — record M2Mapping inputs
cd /root/real2sim2real/warehouse/ours_rosbag
rosbag record /aft_mapped_to_init /origin_img /cloud_registered_body \
              /tf /tf_static /path \
              -O m2mapping_<scene_name> -b 2048

# T4 — play raw bag
rosbag play --clock <raw_bag>.bag
```

When playback ends: stop T3 first, then T2.

## Verify

```bash
rosbag info m2mapping_<scene_name>.bag
```

Required topics (rates approximate):
- `/aft_mapped_to_init` (~30 Hz, `nav_msgs/Odometry`)
- `/cloud_registered_body` (~15 Hz, `sensor_msgs/PointCloud2`)
- `/origin_img` (~15 Hz, `sensor_msgs/Image`)

Frame counts won't match the raw bag — FAST-LIVO2 drops pre-init images and emits sub-scan deskewed clouds at the LIO update rate. This is normal.

## Troubleshooting

- **Drift / colored map ghosting**: tune `time_offset.img_time_offset` in `avia_realsense.yaml`.
- **No LiDAR points / preprocessing crash**: set `ros_driver_bug_fix: true`.
- **Init never converges**: check that `extrin_calib.extrinsic_T/R` (IMU→LiDAR) matches your unit; check `gravity_align_en`.
- **Wrong camera projection in M2Mapping later**: the modified FAST-LIVO2 publishes images at original resolution — `camera_realsense.yaml` intrinsics must match the actual recorded resolution.

## Next step

Train M2Mapping on the recorded bag — see `src/M2Mapping/README.md`.
