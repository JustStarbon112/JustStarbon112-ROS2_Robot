# Lidar orientation (C1M1) - verified 2026-10-20

> Báo cáo định hướng và phép đo lịch sử. Cấu hình được nạp hiện tại nằm ở
> `config/robot.yaml` và URDF/Xacro; xác minh hai nguồn đó cùng scan vật lý trước
> khi đổi góc lidar. Tham chiếu trạng thái dự án:
> [`docs/PROJECT_STATE_AND_RECOVERY.md`](../../docs/PROJECT_STATE_AND_RECOVERY.md).

## Final state

The whole robot uses ONE convention: origin at the robot centre, **X towards
the nose (the camera side), Y to the left, Z up** - `base_link`,
`base_footprint`, `imu_link`, `lidar_visual_link`, `laser` and the wheel
frames all follow it.

| what | value | why |
|---|---|---|
| C1M1 "dead ahead" (driver scan angle 0) | points to the robot **REAR** (same side as the USB cable) | the operator saw the beam drawn 180 deg away from the real one in RViz |
| `laser` frame | yaw **0 deg**, xyz 0.1028, 0, **0.185** (đo 2026-11-15, ADR-018; trước 0.1800506) | the frame follows the robot convention like the camera, and the scan is rotated to match it |
| `/scan/local` (RViz, SLAM, Nav2) | `angle_min` shifted by **+180 deg** (`align_scan_to_robot_frame`) | the raw driver scan counts from the rear; the rotation makes scan angle 0 = the robot's nose, i.e. the same direction as the frame's +X |
| sector logic (safety) | uses the **raw** scan + `lidar_yaw_offset_deg = 180` | same reason, applied on the raw angles so the clearances look where the robot points |
| `lidar_visual_link` (housing mesh) | yaw 0, USB towards the rear | that is how the machine is really wired |

Cross-checks after the change:

* `/scan/local` angle 0 deg (robot nose) = **1.27 m** - exactly the cardboard
  box standing in front of the USB camera.
* robot 180 deg (rear) = INF - nothing behind the robot, as in the picture.
* The raw scan still shows the very close obstacle (0.28 m) on the robot's
  right, outside the camera's field of view.

## History (why 180 deg and not 0)

* Datasheet (Slamtec RPLIDAR C1): "The RPLIDAR C1 adopts a coordinate system
  of the left hand. The dead ahead of the sensors is the x-axis ... the
  rotation angle increases as the device rotates clockwise." -> driver scan
  index 0 = the device's "dead ahead" axis.
* `sllidar_ros2` adds no offset of its own (`angle_min = 0` internally,
  `inverted = false`), so the published scan keeps the device axis.
* CAD: `meshes/rplidar_c1_upright.stl` carries the device frame - dead ahead
  on +X, USB connector on -X, window up. The robot is wired with the cable
  towards the rear, so the device's dead ahead axis points backwards.

## TF tree

Only frames the operator has to recognise are kept; the tier-2 devices (four
ultrasonic stations + USB camera) lost their frames - they only added
unnamed axes in the middle of the robot. The camera node stamps its images
with `base_link` (`config/robot.yaml` -> `usb_camera.frame_id`) and the Range
messages use `base_link` as well.

**Every component frame sits on the BOTTOM face of its component** and starts
at the 0 deg position of the three axes (X = nose, Y = left, Z = up).

| frame | xyz in base_link | note |
|---|---|---|
| `laser` | 0.1028, 0, **0.185**, yaw 0 (ADR-018, 2026-11-15) | SCAN ORIGIN = middle of the scan window, measured 250 mm above the floor (lid 260 mm); earlier CAD value 0.1800506 put it on the lid. The datasheet puts the device origin at "the rotating center of the range scanner core", so the frame has to be exactly there. |
| (housing mesh) | drawn 21.2 mm below the frame | on the same `laser` link, so the tree has one frame per component |
| `imu_link` | 0, 0, **0.138**, yaw 0 | bottom of the MPU6050 board (board 138..142 mm) |
| `*_wheel_zero_link` | wheel x/y, **-0.0638**, yaw 0 | tyre contact patch (axle -25 mm - 38.8 mm radius) |
| wheels (visual) | | Static URDF wheel meshes. RViz marker copies were removed because they overlapped the URDF meshes and flickered; wheel rotation is not animated in RViz. |

The black markers stay with their component while the frame moved: the MPU
board is drawn 2 mm above its frame, the wheel axle pin 38.8 mm above it.
The RViz display used for the tree is the single `TF (diagnostic)` one with
`Marker Scale: 0.25` - the scale only lengthens the axes, the shaft diameter
stays the same, and whether the tree is shown at all is the operator's
choice.

Every frame keeps the robot convention, so in RViz the axes read the machine
state directly: the Z axis of the tree tilts when the nose dips over a speed
bump, the X axis of the wheel frames is the wheel's 0 deg phase reference next
to the rotating wheel frame.

## Cửa sổ RViz

* `app.py` mở **2 cửa sổ**: dashboard (giao diện) + RViz 2D (bản đồ).
* Cửa sổ **3D không tự mở** - nút **"Cửa sổ 3D: Mở / Đóng"** trên
  dashboard mở/đóng nó (launch riêng `rviz_3d.launch.py`, không respawn nên
  đóng là đóng thật).  Nút tự cập nhật trạng thái kể cả khi bạn tự tắt
  cửa sổ bằng tay.
* `app2.py` giữ nguyên 2 cửa sổ RViz (truyền `rviz_3d:=true`).

## Open items

* The four ultrasonic sensors return `null` in the ESP32 telemetry
  (`sensor_cm: [null,null,null,null]`), so they cannot be used as an
  independent cross-check of the lidar sectors until they are re-wired.
* The raw `/scan` topic of the driver still uses the device angles
  (`angle_min = -180 deg`). Only `/scan/local` is rotated. If some new
  consumer subscribes to `/scan` directly it has to add the same 180 deg.
* A 30 s ground test worth doing when the robot is back on the floor: park
  it, put a box in front of the nose, and check the front sector drops to
  the box's distance.
