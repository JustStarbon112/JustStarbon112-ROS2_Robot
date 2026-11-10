# LabVIEW telemetry-only connection

Nav2 has one goal owner: the Ubuntu dashboard (`app.py`). Goals and saved
delivery routes are selected in the normalized map tab. LabVIEW and the
Windows Python adapter do not submit AI jobs, destinations, or velocity
commands to the robot.

## TCP topology

```text
Ubuntu app.py / ROS telemetry bridge
          │ TCP → Pi:5003 (telemetry forwarder)
          │                    │ TCP → Windows:5002
          └────────────────────┴→ import_socket_dual.py
                                      ├─ writes Documents/labview_robot_logs/robot_motion.csv
                                      └─ connects as client to LabVIEW TCP server at Windows:5000
```

The Pi address is `192.168.137.67`; the Windows computer on the hotspot is
`192.168.137.240`. In the dashboard's **LabVIEW TCP** tab, use Pi IP
`192.168.137.67`, port `5003`, then click **KẾT NỐI**. The Pi forwards this
telemetry connection to Windows TCP `5002`.

## Run on Windows

Copy the current `tools/labview/import_socket_dual.py` to Downloads and run:

```powershell
python "$env:USERPROFILE\Downloads\import_socket_dual.py"
```

It listens for robot telemetry on `0.0.0.0:5002`, connects as a client to the
VI's TCP server at `127.0.0.1:5000`, and appends telemetry to `robot_motion.csv`.
It retries the LabVIEW connection if the VI is opened later. It does not
generate sample objects and has no socket connection to Nav2.

In the VI, start a TCP server on port `5000` and read newline-delimited UTF-8
JSON from the Python client. Update the matching indicator when a message has
`status="DONE"`, `reached=true`, and `indicator_on=true`; use
`indicator_label` (or `goal_label`) to choose the indicator. For example, the
saved map labels `item red`, `item green`, and `item trash` should map to the
three corresponding LEDs. Clear the LED on a new `SENDING` event, or keep the
last completed indicator lit if that is preferred by the HMI design.

Example event:

```json
{"type":"robot_status","status":"DONE","route_id":"...","goal_label":"item red","reached":true,"indicator_on":true,"indicator_label":"item red","map_x":0.8,"map_y":1.1,"map_yaw":0.2,"vx":0.0,"vy":0.0,"wz":0.0}
```

The route loop in the dashboard can be finite or infinite. Each completed
waypoint emits its own `DONE` event with the saved label, so the VI can light
the matching indicator while the robot continues to the next point. A
`ROUTE_DONE`, `FAILED`, or `CANCELED` event ends the active route.

## Safety and ownership

- Select destinations and start/stop route loops in the Ubuntu dashboard.
- Do not run an old AI sample generator or any script that sends `class`,
  `BIN_1`, `BIN_2`, `REJECT`, or Nav2 goals to the robot.
- TCP `5002` is robot telemetry into the Windows adapter; TCP `5000` is
  telemetry from the adapter to LabVIEW. Neither is a robot command channel.
- The legacy Pi:5000-to-Nav2 relay is no longer started by `app.py` and its
  source has been removed.
