# WT OpenMV Vision + LiDAR person safety interlock

This package adds a fail-safe interlock around autonomous navigation.

## Files

- `wt_openmv_vision/`: ROS1 Noetic vision package with the new
  `safety_interlock.py`, `safety.yaml`, and `safety.launch`.
- `real_nav_safe.launch`: place in
  `~/tarkbot_ws/src/tarkbot_navigation/launch/`.
- `real_navigation_safe.launch`: optional one-command bringup + localization
  + safe move_base.

## Person safety rule

Navigation publishes `/nav_cmd_vel`. The safety node is the only publisher of
`/cmd_vel` to the chassis.

The car stops when both conditions are true:

1. `/scan_filtered` has a return within `0.40 m` in the front sector
   (`front_angle_deg: 35`).
2. `/vision/persons` has a qualifying YOLO person detection.

The LiDAR detects an obstacle, not a person by itself. The interlock requires
both signals.

After the combined condition clears, the car stays stopped for
`person_hold: 1.5 s`.

If the same close person remains for `avoid_after_sec: 15.0 s`, the hard stop
is released at reduced speed (`avoid_speed_scale: 0.5`). The existing
`move_base/TEB` local planner then attempts a bypass using the LiDAR obstacle
in the local costmap. If there is no safe path, TEB will not produce one and
the car remains stopped; the interlock does not force the car through a person.

Missing or stale scan/vision/navigation data is fail-safe STOP.

## Traffic-light far detection

LiDAR is not used to measure traffic-light distance; it may not see a raised
light. The visual classifier now has a near-field gate:

- `tl_min_box_height_ratio: 0.04`
- `tl_min_box_width_ratio: 0.015`

YOLO traffic-light boxes smaller than these ratios are treated as `none`
(too far) instead of stopping the car far away. When the box becomes large
enough, the red/yellow/green state is applied.

`tl_allow_roi_fallback: true` keeps the fixed-ROI fallback for a near light
that YOLO misses. If the ROI still reacts to a far light, set it to `false`
or tune `tl_roi` to the near stop area. These values must be calibrated on
the real camera; there is no reliable monocular distance without calibration.

The safety node defaults to `require_traffic: false`, so the requested person
interlock works without a traffic-light message. Set it to `true` if the
traffic-light rule must also gate motion.

## Deploy

```bash
cd ~/tarkbot_ws/src
unzip -o ~/wt_openmv_vision_safety.zip
cp real_nav_safe.launch real_navigation_safe.launch \
  ~/tarkbot_ws/src/tarkbot_navigation/launch/
cd ~/tarkbot_ws
catkin_make
source devel/setup.bash
```

Install visual runtime dependencies:

```bash
sudo apt install python3-opencv python3-numpy python3-serial
python3 -m pip install --user onnxruntime==1.16.3
```

## Run order

Everything starts together from one navigation command. `real_navigation_safe.launch`
includes the vision node and the safety interlock; do not launch `safety.launch`
separately in normal operation.

```bash
roslaunch tarkbot_navigation real_navigation_safe.launch \
  map:=$HOME/tarkbot_ws/src/tarkbot_navigation/maps/tarkbot_map.yaml \
  camera_port:=/dev/ttyACM0
```

Or use the helper script:

```bash
~/start_navigation_safe.sh \
  $HOME/tarkbot_ws/src/tarkbot_navigation/maps/tarkbot_map.yaml
```

For debugging without the vision/safety nodes, set `start_vision:=false` and/or
`start_safety:=false`. In normal competition operation leave both true. The old
`wt_openmv_vision/launch/vision.launch` default `start_control:=true` is not used
by this launch; it is overridden to false so the safety node is the only
`/cmd_vel` publisher.

Do not run teleop or any other node that publishes `/cmd_vel` at the same time.

## Check

```bash
rostopic info /cmd_vel
rostopic echo /vision/allow_drive
rostopic echo /nav_cmd_vel
rostopic echo /cmd_vel
rostopic echo /vision/persons
```

`/cmd_vel` should have exactly one publisher: `wt_openmv_safety_interlock`.
