# ThrusterSystem

Custom Gazebo Harmonic thruster for the Slocum AUV.

Input:
- `/auv/thruster_cmd`
- type: `gz.msgs.Double`
- normalized range: `[-1, 1]`

Outputs:
- `/auv/thruster_thrust` in N
- `/auv/propeller_omega` in rad/s

The plugin:
1. Converts normalized command to a target propeller angular velocity.
2. Applies a first-order motor response.
3. Computes thrust using:

       T = rho * Kt * D^4 * omega * |omega|

4. Rotates the configured body-frame thrust axis into world coordinates.
5. Applies the force to `base_link`.
6. Commands `propeller_joint` to spin at the calculated angular velocity.
7. Zeros the command if messages stop for longer than `command_timeout`.

## Build

```bash
source /opt/ros/jazzy/setup.bash

cd /home/carlos/dev/AUV/plugins/thruster_system
mkdir -p build
cd build

cmake ..
cmake --build . -j"$(nproc)"
```

Expected:

```text
build/libThrusterSystem.so
```

## Slocum model.sdf

Add at model level:

```xml
<plugin
  filename="ThrusterSystem"
  name="auv::ThrusterSystem">

  <link_name>base_link</link_name>
  <joint_name>propeller_joint</joint_name>

  <command_topic>/auv/thruster_cmd</command_topic>

  <fluid_density>1027.0</fluid_density>

  <!-- Initial estimates; tune these against real propeller data -->
  <propeller_diameter>0.20</propeller_diameter>
  <thrust_coefficient>0.004422</thrust_coefficient>

  <!-- 200 rad/s ~= 1910 RPM -->
  <max_angular_velocity>200.0</max_angular_velocity>

  <time_constant>0.15</time_constant>
  <deadband>0.02</deadband>
  <command_timeout>0.5</command_timeout>

  <!-- Change if the Slocum nose is not +X -->
  <axis_x>1.0</axis_x>
  <axis_y>0.0</axis_y>
  <axis_z>0.0</axis_z>
</plugin>
```

## Plugin path

Add:

```text
/home/carlos/dev/AUV/plugins/thruster_system/build
```

to `GZ_SIM_SYSTEM_PLUGIN_PATH`.

## Test

Start with 20%:

```bash
gz topic -t /auv/thruster_cmd \
  -m gz.msgs.Double \
  -p 'data: 0.2'
```

The command timeout is 0.5 seconds, so a one-shot message will only pulse the
thruster. For a sustained manual test:

```bash
while true; do
  gz topic -t /auv/thruster_cmd \
    -m gz.msgs.Double \
    -p 'data: 0.2'
  sleep 0.1
done
```

Stop with Ctrl+C.

Diagnostics:

```bash
gz topic -e -t /auv/thruster_thrust
gz topic -e -t /auv/propeller_omega
```

Reverse:

```bash
while true; do
  gz topic -t /auv/thruster_cmd \
    -m gz.msgs.Double \
    -p 'data: -0.2'
  sleep 0.1
done
```

## Important

The diameter and thrust coefficient are initial simulation parameters, not
identified parameters for the real Slocum propeller. Tune them from propeller
data, bollard-pull measurements, or a known vehicle speed / thrust model before
using the simulator for quantitative validation.
