# ds_dbw_joystick_demo
ROS2 interface to Dataspeed drive-by-wire platforms

Launch the drive-by-wire and the demo
```bash
ros2 launch ds_dbw_joystick_demo joystick_demo.launch.xml sys:=true
```

Launch the drive-by-wire and the demo and only send brake commands
```bash
ros2 launch ds_dbw_joystick_demo joystick_demo.launch.xml sys:=true steer:=false brake:=true thrtl:=false shift:=false misc:=false
```

Launch the drive-by-wire and the demo and specify all steer options
```bash
ros2 launch ds_dbw_joystick_demo joystick_demo.launch.xml sys:=true steer_cmd_type:=angle steer_max:=500.0 steer_rate:=0.0 steer_accel:=0.0
```

Launch the drive-by-wire and the demo and specify all brake options
```bash
ros2 launch ds_dbw_joystick_demo joystick_demo.launch.xml sys:=true brake_cmd_type:=pressure brake_min:=0.0 brake_max:=80.0 brake_inc:=0.0 brake_dec:=0.0
ros2 launch ds_dbw_joystick_demo joystick_demo.launch.xml sys:=true brake_cmd_type:=accel brake_min:=0.1 brake_max:=-8.0 brake_inc:=0.0 brake_dec:=0.0
```

Launch the drive-by-wire and the demo and specify all throttle options
```bash
ros2 launch ds_dbw_joystick_demo joystick_demo.launch.xml sys:=true thrtl_cmd_type:=percent thrtl_min:=0.0 thrtl_max:=100.0 thrtl_inc:=0.0 thrtl_dec:=0.0
```

Launch the drive-by-wire and the demo for steering control via lane-keep without brake/throttle
```bash
ros2 launch ds_dbw_joystick_demo joystick_demo.launch.xml sys:=true steer_cmd_type:=angle steer_max:=30.0 brake:=false thrtl:=false shift:=false
```

Launch the drive-by-wire and the demo for ULC speed control with automatic accel/decel limits
```bash
ros2 launch ds_dbw_joystick_demo joystick_demo.launch.xml sys:=true ulc:=true ulc_cmd_type:=velocity ulc_speed:=10.0 ulc_accel:=0.0 ulc_decel:=0.0
```

# Parameters

See [joystick_demo.launch.xml](launch/joystick_demo.launch.xml) for a complete list of args

* `steer` Send steer commands. Default `true`
* `steer_cmd_type` Steer command type. Default `percent`. Options: `torque` `angle` `curvature` `yaw_rate` `percent`
* `steer_max` Steer command scale factor applied to joystick axis. Default `100.0`% (changes with the value of `steer_cmd_type`)
* `steer_rate` Steer command rate limit in deg/s. Negative for unlimited. Default `0.0` (firmware selects default value)
* `steer_accel` Steer command acceleration limit in deg/s^2. Negative for unlimited. Default `0.0` (firmware selects default value)
* `steer_passthrough` Steer torque passthrough of human input in percent. Default `0.0%`
* `steer_control_mode` Steer command type. Default ``. Options: `unspecified` `park_assist` `lane_keep`
* `brake` Send brake commands. Default `true`
* `brake_cmd_type` Brake command type. Default `percent`. Options: `pressure` `torque` `accel` `accel_acc` `accel_aeb` `pedal_raw` `percent`
* `brake_max` Brake command scale factor applied to joystick axis (with `brake_min`). Default `80.0`% (changes with the value of `brake_cmd_type`)
* `brake_min` Brake command scale factor applied to joystick axis (with `brake_max`). Default `0.0`% (changes with the value of `brake_cmd_type`)
* `brake_inc` Brake command rate limit for increase. Negative for unlimited. Default `0.0` (firmware selects default value) (units change with the value of `brake_cmd_type`)
* `brake_dec` Brake command rate limit for decrease. Negative for unlimited. Default `0.0` (firmware selects default value) (units change with the value of `brake_cmd_type`)
* `brake_precharge` Populate brake AEB precharge in brake command. Default `false` (overlaps with headlight and parking brake buttons)
* `thrtl` Send throttle commands. Default `true`
* `thrtl_cmd_type` Throttle command type. Default `percent`. Options: `pedal_raw` `percent`
* `thrtl_max` Throttle command scale factor applied to joystick axis (with `thrtl_min`). Default `100.0`% (changes with the value of `thrtl_cmd_type`)
* `thrtl_min` Throttle command scale factor applied to joystick axis (with `thrtl_max`). Default `0.0`% (changes with the value of `thrtl_cmd_type`)
* `thrtl_inc` Throttle command rate limit for increase in %/s. Negative for unlimited. Default `0.0` (firmware selects default value)
* `thrtl_dec` Throttle command rate limit for decrease in %/s. Negative for unlimited. Default `0.0` (firmware selects default value)
* `ulc` Send ULC commands instead of throttle. Default `false`
* `ulc_cmd_type` ULC command type. Default `velocity`. Options: `velocity` `accel`
* `ulc_accel` Positive acceleration limit (`ulc_cmd_type`=`velocity`) or scale factor for throttle joystick axis (`ulc_cmd_type`=`accel`). Default `0`m/s^2 (auto) (changes with the value of `ulc_cmd_type`)
* `ulc_decel` Negative acceleration limit (`ulc_cmd_type`=`velocity`) or scale factor for brake joystick axis (`ulc_cmd_type`=`accel`). Default `0`m/s^2 (auto) (changes with the value of `ulc_cmd_type`)
* `shift` Send gear shift commands. Default `true`
* `misc` Send misc commands (turn-signal and others). Default `true`
* `parking_brake` Populate parking brake in misc command. Default `false` (overlaps with headlight and brake AEB precharge buttons)
* `headlights` Populate headlight high-beam in misc command. Default `true` (overlaps with parking brake and brake AEB precharge buttons)
* `ignore` Set ignore flag in steer/brake/thrtl command messages. Default `false`
* `enable` Enable/disable DBW with game controller left/right bumper buttons. Default `true`
* `buttons` Enable/disable DBW with system enable/disable buttons. Default `true`
* `system_dynamic` Send system dynamic mode change commands when system mode is Dynamic or DynamicWithBtn. Default `false`
* `system_faults` Individual faults contribute to system enable/disable (when ROS is responsible for system sync and not DBW). Default `true`
* `system_overrides` Individual overrides contribute to system enable/disable (when ROS is responsible for system sync and not DBW). Default `true`

# Controls

Logitech F310 Gamepad controls:

* Disable
    * Left Bumper
* Enable
    * Right Bumper
* Brakes
    * Left Trigger
* Throttle
    * Right Trigger
* Steering
    * Left/right of either joystick axis
    * Hold back or start to get full steering range, otherwise half
* Turn Signals
    * D-Pad left/right toggle on/off
* Hazard lights
    * D-Pad up toggle on/off
* Headlight high-beams
    * D-Pad down
* Parking brake (disabled by default)
    * D-Pad down (on), up (off)
* AEB precharge (disabled by default)
    * D-Pad down
* System dynamic mode changes (disabled by default)
    * D-Pad down (Partial), up (AllOrNone)
