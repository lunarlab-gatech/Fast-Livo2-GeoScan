# FAST-LIVO2 with RealSense (Pinhole) Camera

This guide covers running FAST-LIVO2 with a **RealSense color camera** + **Livox Mid360** LiDAR, alongside the existing fisheye-based setup.

---

## Running

**Terminal 1** — launch SLAM:
```bash
roslaunch fast_livo mapping_mid360_realsense.launch
```

**Terminal 2** — play the bag:
```bash
rosbag play /root/real2sim2real/warehouse/ours_rosbag/data_single_office_realsense.bag
```

No rebuild required — the same `fastlivo_mapping` binary handles both cameras; only the YAML changes.

The bag publishes the RealSense color image as raw `sensor_msgs/Image` on `/camera/color/image_raw`, which is what FAST-LIVO2 subscribes to directly — no `image_transport` republish needed.

### Files used

| File | Purpose |
|---|---|
| [launch/mapping_mid360_realsense.launch](launch/mapping_mid360_realsense.launch) | Loads the two configs below |
| [config/mid360_realsense.yaml](config/mid360_realsense.yaml) | LiDAR/IMU + image topic + LiDAR↔Camera extrinsics (`Rcl`, `Pcl`) |
| [config/camera_realsense.yaml](config/camera_realsense.yaml) | Camera intrinsics + distortion |

The original fisheye setup ([mapping_mid360.launch](launch/mapping_mid360.launch), [mid360.yaml](config/mid360.yaml), [camera_equidistant_mid360.yaml](config/camera_equidistant_mid360.yaml)) is untouched.

### Bag topic check

```bash
rosbag info <bag> | grep -E "/camera|/livox"
```

Expected (this bag): raw `/camera/color/image_raw`, `/livox/lidar`, `/livox/imu`, `/handsfree/imu`, plus the two fisheye streams `/{left,right}_camera/image/compressed`.

If a future bag publishes the RealSense image only as `compressed` (e.g. `/camera/color/image_raw/compressed`), add an `image_transport` republish to the launch:
```xml
<node pkg="image_transport" type="republish" name="republish"
      args="compressed in:=/camera/color/image_raw raw out:=/camera/color/image_raw"
      output="screen" respawn="true"/>
```

---

## Camera-model clarification

A camera model has **two independent parts** — confusing them is the most common source of error.

### Part 1 — Projection (3D ray → ideal pixel)
- **Pinhole**: `u = fx·X/Z + cx`. For normal lenses (≲90° FOV).
- **Equidistant projection**: uses ray angle θ instead of `X/Z`. For fisheye (>120° FOV).

### Part 2 — Distortion (correct lens imperfection)
- **Radial-tangential (radtan)**: `k1, k2, p1, p2`. Standard for normal lenses.
- **Equidistant distortion (`cv::fisheye`)**: `k1, k2, k3, k4`. A polynomial in θ.

> ⚠ "Equidistant" appears in both Part 1 (a projection) and Part 2 (a distortion polynomial). They are different things.

### Naming across tools

| Kalibr `camera_model` + `distortion_model` | FAST-LIVO2 `cam_model` | YAML fields |
|---|---|---|
| `pinhole` + `radtan` | `Pinhole` | `cam_d0..cam_d3` (= k1, k2, p1, p2) |
| `pinhole` + `equidistant` | `EquidistantCamera` | `k1, k2, k3, k4` |

**Trap:** FAST-LIVO2's `EquidistantCamera` is named after the *distortion*, not the projection. Internally it still uses pinhole projection — it just applies equidistant distortion on top. Despite the fisheye-sounding name, it is the correct choice for any Kalibr `pinhole-equidistant` calibration.

### This RealSense

Kalibr output:
```
camera_model: pinhole
distortion_model: equidistant
intrinsics:        [868.11, 867.80, 644.03, 369.69]   # fx, fy, cx, cy
distortion_coeffs: [0.4241, 0.2714, -2.0521, 3.1937]  # k1..k4
resolution:        [1280, 720]
```

Equivalent classes / names (all the same math):
- Kalibr: `pinhole-equidistant`
- aslam: `EquidistantDistortedPinholeCameraGeometry`
- FAST-LIVO2: `EquidistantCamera` ← what `camera_realsense.yaml` uses

Using `cam_model: Pinhole` here would be wrong: FAST-LIVO2 would interpret `[0.4241, 0.2714, -2.0521, 3.1937]` as radtan `[k1, k2, p1, p2]` and apply a completely different distortion equation.

---

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| Image and point cloud misaligned in RViz | `Rcl`/`Pcl` extrinsics, or `img_time_offset` ([mid360_realsense.yaml:19](config/mid360_realsense.yaml#L19)) |
| Tracking diverges immediately | `cam_model` set to `Pinhole` instead of `EquidistantCamera` |
| No image | `img_topic` mismatch — check `rostopic hz /camera/color/image_raw` while the bag plays |
| `Preprocess: Output point number: 0` every frame | Mid360 returning all-zero points (e.g. cap left on the LiDAR, sensor not initialized). Quick check: `python3 -c "import rosbag; b=rosbag.Bag('<bag>'); m=next(b.read_messages(topics=['/livox/lidar']))[1]; print(sum(1 for p in m.points if p.x or p.y or p.z), '/', len(m.points))"` — should be near 100% nonzero. |
