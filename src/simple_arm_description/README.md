# simple_arm_description

Xacro model of the simple 6-DOF teaching arm (Lessons 1-3). Template: `rb3_description` (joint.yaml + link.yaml + generic macros).

- `robots/simple_arm/joint.yaml`: joint frames, axes, limits. Link lengths live here only.
- `robots/simple_arm/link.yaml`: radius, color, mass per link. Link length is read from the child joint.
- `robots/simple_arm.xacro`: generic `link` / `joint` macros. `robots/simple_arm.urdf.xacro`: top-level model.
- Masses, efforts and velocities are PLACEHOLDERS, not hardware data.

## Check (Lesson 1)
```bash
source /opt/ros/jazzy/setup.bash && source ~/work_ros2/simple_arm_ws/install/setup.bash
xacro $(ros2 pkg prefix simple_arm_description)/share/simple_arm_description/robots/simple_arm.urdf.xacro > /tmp/simple_arm.urdf
check_urdf /tmp/simple_arm.urdf            # Successfully Parsed XML
ros2 launch simple_arm_description display.launch.py          # RViz + joint sliders
ros2 run tf2_ros tf2_echo base_link tool_tcp                  # zero pose: Translation [0, 0, 0.900]
```

## Status
- TESTED (local PC, Ubuntu 24.04 / Jazzy): colcon build, xacro, check_urdf, launch without warnings, tf2_echo z = 0.900.
- UNVERIFIED: visual look in RViz and joint sliders (RViz started, not inspected); joint limits not exercised.
