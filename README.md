# Drone UNO – ArduPilot MAVROS ROS2 Mission Manager

## Overview
This repository contains a ROS2-based mission control node developed as
a learning project to understand ArduPilot SITL integration using MAVROS.

The project focuses on arming, takeoff, offboard control using setpoints,
and basic mission flow management.

## Active Node
- `mission_manager.py`

This node handles:
- Vehicle state monitoring
- Arming and mode switching
- Takeoff using MAVROS takeoff service
- Position setpoint control after takeoff
- RTL / RTH logic

Other nodes in the package are experimental and kept for reference.

## Tested Environment
- ArduPilot SITL
- ROS2 Humble
- MAVROS

## Notes
This is a student learning project and will be extended and refactored
in future iterations.
