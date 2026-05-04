# FAST-LIVO2 with Fisheye Camera (Right Camera) + Mid360

Two flows are supported:

- **Flow A — Raw fisheye:** play the original bag, FAST-LIVO2 handles equidistant distortion online.
- **Flow B — Pre-undistorted pinhole:** convert the bag once with `undistort_bag.py`, then play the converted bag against a pinhole config. Useful when downstream tools (e.g. 3dgrut) prefer pinhole `cameras.txt`.

The same `fastlivo_mapping` binary is used in both flows; only the YAML / launch differs.

---

## Flow A — Raw fisheye

```bash
# Terminal 1
roslaunch fast_livo mapping_mid360.launch

# Terminal 2
rosbag play /root/real2sim2real/warehouse/ours_rosbag/data_single_office.bag
```

### Files used

| File | Purpose |
|---|---|
| [launch/mapping_mid360.launch](launch/mapping_mid360.launch) | Loads the two configs below + a `compressed → raw` republish |
| [config/mid360.yaml](config/mid360.yaml) | LiDAR/IMU + image topic + LiDAR↔Camera extrinsics (`Rcl`, `Pcl`) |
| [config/camera_equidistant_mid360.yaml](config/camera_equidistant_mid360.yaml) | Equidistant intrinsics (`fx, fy, cx, cy, k1..k4`) |

Image topic in bag is `/right_camera/image/compressed`; the launch republishes to `/right_camera/image` (raw) which FAST-LIVO2 subscribes to.

Output (point cloud, COLMAP-style poses) lands in `LOG/`.

---

## Flow B — Pre-undistorted pinhole

This flow rewrites the bag once: fisheye images on `/right_camera/image/compressed` get undistorted to a virtual pinhole and republished as raw `sensor_msgs/Image` on `/right_camera/image`. All other topics pass through unchanged.

### 1. Convert the bag(s)

```bash
python3 /root/undistort_bag.py \
  /root/real2sim2real/warehouse/ours_rosbag/data_single_office.bag \
  /root/real2sim2real/warehouse/ours_rosbag/data_single_office_undist.bag
```

The script uses `cv2.fisheye.initUndistortRectifyMap` with a *centered* virtual pinhole:
- `K_new = K` with `fx, fy *= FOCAL_SCALE` (default `0.6` — zooms out so more FOV is preserved)
- `cx, cy` reset to image center `((W-1)/2, (H-1)/2)` (avoids the asymmetric crop produced by `estimateNewCameraMatrixForUndistortRectify(balance=0.0)`)

Resulting intrinsics (printed by the script and matching [config/camera_pinhole_mid360.yaml](config/camera_pinhole_mid360.yaml)):
```
fx=280.466  fy=280.083  cx=639.5  cy=511.5  (1280×1024, no distortion)
```

To preview the undistortion before committing to the conversion:
```bash
python3 /root/undistort_preview.py
# writes 6 side-by-side PNGs (orig | undistorted) to /root/undistort_preview/
```

### 2. Run

```bash
# Terminal 1
roslaunch fast_livo mapping_mid360_pinhole.launch

# Terminal 2
rosbag play /root/real2sim2real/warehouse/ours_rosbag/data_single_office_undist.bag
```

### Files used

| File | Purpose |
|---|---|
| [launch/mapping_mid360_pinhole.launch](launch/mapping_mid360_pinhole.launch) | Same as Flow A but loads pinhole yaml; no republish (bag has raw images) |
| [config/mid360.yaml](config/mid360.yaml) | Same LiDAR/IMU/extrinsic config as Flow A |
| [config/camera_pinhole_mid360.yaml](config/camera_pinhole_mid360.yaml) | Pinhole intrinsics matching `undistort_bag.py` (`d0..d3 = 0`) |
| `/root/undistort_bag.py` | Bag converter (compressed fisheye → raw pinhole) |
| `/root/undistort_preview.py` | Sanity-check preview script |

### Why centered pinhole, not `estimateNewCameraMatrixForUndistortRectify`?

Coco-LIC uses `cv::fisheye::estimateNewCameraMatrixForUndistortRectify(..., balance=0.0)` and feeds the auto-computed `K_new` into its tracker. That works for them because the same off-center `K_new` is used for both undistortion and projection — internally consistent.

For our cameras (`cx=658.8` already slightly off-center in the equidistant calibration), `balance=0.0` produced `cx≈1031` and asymmetric stretching that hurt FAST-LIVO2's photometric patch tracker. The centered + manual focal-scale approach yields visually symmetric output and FAST-LIVO2 just sees a clean pinhole. `FOCAL_SCALE` is the FOV-vs-resolution knob (1.0 = original fx, heavy crop; 0.6 = current; 0.5 = wider FOV but corner stretching).

### 3dgrut / COLMAP export

FAST-LIVO2 hardcodes `EQUIDISTANT` in `cameras.txt` (see [src/vio.cpp:140](src/vio.cpp#L140)). After Flow B, your images are pinhole — patch the line in the output file:

```bash
sed -i 's/^1 EQUIDISTANT/1 PINHOLE/' \
  /root/catkin_ws/src/FAST-LIVO2/Log/Colmap/sparse/0/cameras.txt
```

(Same params, different model name. 3dgrut accepts `PINHOLE` natively.)

---

## Troubleshooting

| Symptom | Likely cause |
|---|---|
| `Preprocess: Output point number: 0` for every frame | LiDAR returning all-zero points (sensor cap left on, sensor uninitialized, or driver issue). Verify with: `python3 -c "import rosbag; b=rosbag.Bag('<bag>'); m=next(b.read_messages(topics=['/livox/lidar']))[1]; print(sum(1 for p in m.points if p.x or p.y or p.z), '/', len(m.points))"` |
| Image arrives but VIO diverges | `cam_model` mismatch (Flow A needs `EquidistantCamera`; Flow B needs `Pinhole`) |
| No image messages | Compressed topic but no republish — check `rostopic hz /right_camera/image` while bag plays |
| Black borders / corner stretching in undistorted images | `FOCAL_SCALE` too low (try `0.7`); or use Flow A instead |
