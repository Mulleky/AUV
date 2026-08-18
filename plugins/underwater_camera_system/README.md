# UnderwaterCameraSystem

Gazebo Harmonic (gz-sim8) system plugin implementing DAVE-style underwater
image degradation using an RGB-D camera.

The DAVE documentation exposes per-channel attenuation coefficients and an RGB
background colour but does not publish the implementation equation. This plugin
keeps those same controls and uses a Beer-Lambert transmission model:

    T_c(d) = exp(-beta_c * d)
    I_out,c = I_in,c * T_c(d) + B_c * (1 - T_c(d))

This reproduces the documented behaviour:
- red attenuates faster than green and blue,
- contrast decreases with range,
- distant / open-water pixels converge toward the configured background colour.

Default DAVE murky-coastal parameters:
- attenuationR = 0.8
- attenuationG = 0.5
- attenuationB = 0.2
- backgroundR = 85
- backgroundG = 107
- backgroundB = 47

## Sensor SDF

Add a normal Gazebo Harmonic RGB-D camera to a link:

```xml
<sensor name="underwater_camera" type="rgbd_camera">
  <always_on>true</always_on>
  <update_rate>15</update_rate>
  <visualize>true</visualize>
  <topic>/underwater_camera</topic>

  <camera>
    <horizontal_fov>1.0472</horizontal_fov>

    <image>
      <width>640</width>
      <height>480</height>
      <format>RGB_INT8</format>
    </image>

    <clip>
      <near>0.1</near>
      <far>20.0</far>
    </clip>
  </camera>
</sensor>
```

Gazebo RGB-D cameras publish:
- `/underwater_camera/image`
- `/underwater_camera/depth_image`

Attach the system plugin at MODEL level:

```xml
<plugin
  filename="UnderwaterCameraSystem"
  name="auv::UnderwaterCameraSystem">

  <image_topic>/underwater_camera/image</image_topic>
  <depth_topic>/underwater_camera/depth_image</depth_topic>
  <output_topic>/underwater_camera/simulated_image</output_topic>

  <attenuationR>0.8</attenuationR>
  <attenuationG>0.5</attenuationG>
  <attenuationB>0.2</attenuationB>

  <backgroundR>85</backgroundR>
  <backgroundG>107</backgroundG>
  <backgroundB>47</backgroundB>

  <max_range>20.0</max_range>
</plugin>
```

## Build on Ubuntu 24.04 / ROS 2 Jazzy / Gazebo Harmonic

```bash
source /opt/ros/jazzy/setup.bash

cd /home/carlos/dev/AUV
mkdir -p plugins/underwater_camera_system
# Put this project in that directory.

cd plugins/underwater_camera_system
mkdir -p build
cd build
cmake ..
cmake --build . -j"$(nproc)"
```

Expected library:

```text
build/libUnderwaterCameraSystem.so
```

Before Gazebo:

```bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=/home/carlos/dev/AUV/plugins/underwater_camera_system/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
```

## Inspect output

```bash
gz topic -l | grep underwater_camera
```

Raw Gazebo image topic:

```text
/underwater_camera/simulated_image
```

Bridge to ROS 2:

```bash
ros2 run ros_gz_bridge parameter_bridge \
  /underwater_camera/simulated_image@sensor_msgs/msg/Image@gz.msgs.Image
```

Then:

```bash
ros2 run image_view image_view \
  --ros-args -r image:=/underwater_camera/simulated_image
```
