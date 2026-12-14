^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package ds_dbw_joystick_demo
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

2.4.4 (2026-12-14)
------------------
* Add options for joystick_demo to send ULC commands
* Add option for ULC speed commands instead of throttle commands
* Add option for ULC accel/decel commands instead of throttle/brake commands
* Add SystemSyncMode Dynamic and DynamicWithBtn
* Contributors: Kevin Hallenbeck, Ryan Kaddis

2.4.3 (2026-10-06)
------------------

2.4.2 (2026-09-16)
------------------
* Add options to not disable system due to faults and overrides
* Add option for lane-keep steering control (Mach-E only)
* Contributors: Gabriel Oetjens, Kevin Hallenbeck

2.4.1 (2026-07-29)
------------------

2.4.0 (2026-05-28)
------------------
* ROS Lyrical: C++20, CMake 3.22 minimum, replace ament_target_dependencies() with target_link_libraries()
* Map parking brake to game controller D-Pad
  Disabled by default, overlaps with headlight high-beams and brake AEB precharge
* Map headlight high-beams to game controller D-Pad
  Disable overlapping brake precharge by default
* Add headlights to misc command
* Add option to specify steering torque passthrough percent in command message
* Contributors: Kevin Hallenbeck

2.3.12 (2026-04-06)
-------------------
* Map hazard lights to joystick demo game controller D-Pad up instead of brake pre-charge level 1
* Contributors: Kevin Hallenbeck

2.3.11 (2026-02-19)
-------------------
* Add support for larger positive ACC brake acceleration commands
* Contributors: Kevin Hallenbeck

2.3.10 (2025-12-18)
-------------------

2.3.9 (2025-10-24)
------------------
* Add option to send/receive CAN messages with socketCAN instead of ROS topics
* Document additional launch args
* Contributors: Kevin Hallenbeck, Micho Radovnikovich

2.3.8 (2025-09-17)
------------------
* Revert "Remove option to ignore system enable/disable buttons"
  This reverts commit dc9007f0ba1be1108474dc17c1b27b3a14b01d9c.
* Add option to disable prints for faults in monitor reports
* Contributors: Kevin Hallenbeck

2.3.7 (2025-08-21)
------------------

2.3.6 (2025-08-18)
------------------

2.3.5 (2025-06-27)
------------------

2.3.4 (2025-05-06)
------------------

2.3.3 (2025-03-28)
------------------
* Documentation updates
* Change joystick demo sys launch arg default to true
* Remove option to ignore system enable/disable buttons
* Contributors: Kevin Hallenbeck

2.3.2 (2025-02-18)
------------------
* Add AEB precharge control to brake command and joystick demo
* Contributors: Kevin Hallenbeck

2.3.1 (2024-12-18)
------------------

2.3.0 (2024-11-12)
------------------
* Remove deprecated turn signal from MiscReport and MiscCmd
* Contributors: Kevin Hallenbeck

2.2.3 (2024-09-30)
------------------

2.2.2 (2024-09-09)
------------------

2.2.1 (2024-08-12)
------------------

2.2.0 (2024-07-17)
------------------
* Separate turn signal messages with diagnostics
  Keep functionality in misc cmd/report for a while to ease the transition
* Contributors: Kevin Hallenbeck

2.1.16 (2024-06-17)
-------------------

2.1.15 (2024-06-07)
-------------------

2.1.14 (2024-05-29)
-------------------

2.1.13 (2024-05-13)
-------------------

2.1.12 (2024-04-01)
-------------------

2.1.11 (2024-03-05)
-------------------
* Use system enable/disable buttons when mode-sync is inactive
* Contributors: Kevin Hallenbeck

2.1.10 (2024-02-27)
-------------------
* Add missing rclcpp_components dependency to package.xml
* Contributors: Kevin Hallenbeck

2.1.9 (2024-02-23)
------------------

2.1.8 (2024-02-20)
------------------

2.1.7 (2024-02-12)
------------------
* Add more documentation for DBW2 game-controller joystick-demo
* Steering wheel angle as degrees instead of radians
* Contributors: Kevin Hallenbeck

2.1.6 (2024-01-16)
------------------
* Refactor
* Fix joy device_id
* Contributors: Kevin Hallenbeck

2.1.5 (2024-01-03)
------------------

2.1.4 (2023-12-13)
------------------
* Single package for all platforms with new DBW2 CAN API
* Contributors: Kevin Hallenbeck
