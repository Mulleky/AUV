# BuoyancySystem

Simple Gazebo Harmonic model system plugin for a submerged AUV.

The plugin applies Archimedes buoyancy

    F_b = rho * V * g

in Gazebo world +Z at a configurable center of buoyancy expressed in the
vehicle link frame.

Defaults are based on the Slocum model currently being used:

- fluid density: 1027 kg/m^3
- displaced volume: 0.0679998770412 m^3
- center of buoyancy: (0, 0, 0.06) m
- gravity magnitude: 9.81 m/s^2

These reproduce the buoyancy parameters that were present in the original
Slocum / UUV model.

## Build

```bash
source /opt/ros/jazzy/setup.bash

cd /home/carlos/dev/AUV/plugins/buoyancy_system
mkdir -p build
cd build

cmake ..
cmake --build . -j"$(nproc)"
```

Expected output:

```text
build/libBuoyancySystem.so
```

## Model SDF

Add this at model level inside `<model name="glider_slocum">`:

```xml
<plugin
  filename="BuoyancySystem"
  name="auv::BuoyancySystem">

  <link_name>base_link</link_name>

  <fluid_density>1027.0</fluid_density>
  <volume>0.0679998770412</volume>

  <gravity>9.81</gravity>

  <cob_x>0.0</cob_x>
  <cob_y>0.0</cob_y>
  <cob_z>0.06</cob_z>

  <use_surface>true</use_surface>
  <surface_z>0.0</surface_z>
</plugin>
```

## Plugin path

Add the build directory to `GZ_SIM_SYSTEM_PLUGIN_PATH`:

```bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=\
/home/carlos/dev/AUV/plugins/buoyancy_system/build:\
/home/carlos/dev/AUV/plugins/ocean_current_system/build:\
/home/carlos/dev/AUV/plugins/underwater_camera_system/build:\
${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
```

## What to expect

With the current Slocum values:

    rho * V ~= 69.84 kg

The full vehicle mass is close to this, so the AUV should be approximately
neutrally buoyant instead of accelerating toward the seafloor.

This plugin deliberately implements only buoyancy. Drag / added mass /
thruster forces should be handled separately.
