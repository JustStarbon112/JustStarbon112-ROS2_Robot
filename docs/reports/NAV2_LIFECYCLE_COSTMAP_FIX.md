# Nav2 lifecycle / costmap blank — audit and fix

Date: 2026-12-05  
Scope: Nav2 startup, collision monitor lifecycle, `/scan/local`, dashboard fallback,
RViz costmap visibility. No change to PGM/YAML, `nav2_params.yaml`, controller/planner,
motor firmware, or safety limits.

---

## 1. Log evidence

```text
collision_monitor: Configuring
collision_monitor.rclcpp: failed to send response to
/collision_monitor/change_state (timeout)

smoother_server.rclcpp: failed to send response to
/smoother_server/change_state (timeout)

[ADR-088] navigation/controller_server: activate (state=inactive)
[ADR-088] navigation/controller_server: activate (state=inactive)
...
[ADR-088] navigation/controller_server: chưa active (inactive)

costmap_visualizer: chưa có /global_costmap/costmap
hoặc /local_costmap/costmap mới
```

Direct conclusion: RViz costmap was blank because Nav2 had no active costmap
publisher. This was not a palette or RViz display bug.

---

## 2. Root causes

### A. Two lifecycle managers + dashboard fallback

Before:

```text
lifecycle_manager_navigation       (7 Nav2 servers)
collision_monitor_lifecycle_manager (collision_monitor)
dashboard ADR-088 fallback         (direct configure/activate)
```

All three could transition nodes during startup. `controller_server` could still be
`inactive` while its configure request was pending; the dashboard fallback then sent
`activate`, racing the manager. This left `controller_server` inactive and prevented
costmap publication.

### B. Collision monitor started before local costmap was ready

`collision_monitor` needs:

```text
/local_costmap/published_footprint
/scan/local
```

With a separate autostart manager it configured at the same time as the Nav2 servers.
That produced the `change_state` response timeout.

### C. `/scan/local` startup race

`laptop_controller` correctly gates `/scan/local` on exact-time TF
`odom -> laser`. At startup the first scans were dropped until TF arrived. This is
expected for a moment, but it left local costmap/collision monitor without input if
Nav2 was started too early.

### D. Costmap toggle before Nav2 active

The dashboard allowed the user to request costmap display before
`/global_costmap/costmap` existed. `costmap_visualizer` therefore had nothing to draw.
Once a costmap exists, it publishes `/global_costmap/visual_mesh` normally.

---

## 3. Changes

### `navigation_stack.launch.py`

- Added `collision_monitor` to the single `lifecycle_manager_navigation` node list.
- Order: controller, smoother, planner, behavior, BT, waypoint, velocity smoother,
  collision monitor.
- Kept `TimerAction(period=3.0)` for discovery stabilization.
- Did not add unsupported Humble `service_timeout` parameter.

### `navigation.launch.py`

- Removed `collision_monitor_lifecycle_manager`.
- `collision_monitor` remains launched with its own params, but is owned by the
  navigation lifecycle manager.
- This removes the two-manager `change_state` race.

### `dashboard.py`

- Added `navigation_started_at` and one-shot navigation recovery counter.
- Fallback now starts at **60 s / 90 s / 120 s**, not 25 s.
- `_check_navigation_health()` refuses recovery before 55 s.
- Only one direct fallback attempt per navigation launch. The manager gets the full
  configure window first.
- Reset state on every `start_nav2()`.

### `laptop_controller.py`

- Added one-time info log when `/scan/local` is first published after TF becomes valid:

```text
Đã phát /scan/local: TF odom→laser hợp lệ tại timestamp scan...
```

This makes startup diagnosis unambiguous.

### Tests

```text
src/mecanum_robot/test/test_dashboard_lifecycle_recovery_adr087.py
- single collision lifecycle owner
- no collision_monitor_lifecycle_manager
- new 60/90/120 s recovery schedule
```

---

## 4. Live verification

Manual clean run, no dashboard fallback:

```text
controller_server      active [3]
smoother_server        active [3]
planner_server         active [3]
bt_navigator           active [3]
collision_monitor      active [3]
```

Topics:

```text
/scan/local                   ~6.8–7.2 Hz
/global_costmap/costmap       ~0.9–1.0 Hz
/local_costmap/costmap        present
/global_costmap/visual_mesh   marker with mesh_resource
/local_costmap/visual_mesh    local window + local costmap markers
```

Costmap visualizer published after a transient-local `show` request:

```text
mesh_resource: file:///tmp/mecanum_rviz_textures/global_<hash>.dae
frame_id: map
```

---

## 5. Remaining caveats

- Pi reports `get_throttled=0x50005`; this is an undervoltage hardware condition.
  It can cause USB/serial/DDS dropouts and should be fixed with a stable supply.
- DDS startup still shows transient warnings during the first seconds; these are
  expected while Discovery Server and tunnel endpoints settle.
- The startup sequence still needs a final UI click test from the dashboard button
  on a real floor run; the manual lifecycle path is verified.
- No Nav2 goal or wheel motion was commanded during this audit.

---

## 6. Files changed

```text
src/mecanum_robot/launch/navigation_stack.launch.py
src/mecanum_robot/launch/navigation.launch.py
src/mecanum_robot/mecanum_robot/dashboard.py
src/mecanum_robot/mecanum_robot/laptop_controller.py
src/mecanum_robot/test/test_dashboard_lifecycle_recovery_adr087.py
```
