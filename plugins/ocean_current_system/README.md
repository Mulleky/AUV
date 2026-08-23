# Ocean Current System

Gazebo Harmonic implementation following the DAVE architecture: a world plugin publishes current velocity and a model plugin subscribes and applies the resulting hydrodynamic force.

Features in this version:
- constant 3D current
- first-order Gauss-Markov disturbances
- optional sinusoidal tidal component
- Gazebo Transport current topic
- configurable seawater density and directional effective drag area Cd*A

DAVE also documents stratified CSV profiles and harmonic constituent databases. Those formats are not reproduced here because the public documentation page does not expose enough detail to reproduce them faithfully.

## World plugin SDF

```xml
<plugin filename="OceanCurrentWorldSystem" name="auv::OceanCurrentWorldSystem">
  <topic>/ocean_current</topic>
  <velocity_x>0.50</velocity_x>
  <velocity_y>0.00</velocity_y>
  <velocity_z>0.00</velocity_z>
  <publish_rate>10.0</publish_rate>
  <noise_tau>20.0</noise_tau>
  <noise_sigma_x>0.03</noise_sigma_x>
  <noise_sigma_y>0.02</noise_sigma_y>
  <noise_sigma_z>0.01</noise_sigma_z>
  <tide_amplitude_x>0.10</tide_amplitude_x>
  <tide_amplitude_y>0.00</tide_amplitude_y>
  <tide_amplitude_z>0.00</tide_amplitude_z>
  <tide_period>60.0</tide_period>
  <tide_phase>0.0</tide_phase>
  <random_seed>42</random_seed>
</plugin>
```

## Model plugin SDF

```xml
<plugin filename="OceanCurrentModelSystem" name="auv::OceanCurrentModelSystem">
  <topic>/ocean_current</topic>
  <link_name>base_link</link_name>
  <fluid_density>1027.0</fluid_density>
  <cd_area_x>0.08</cd_area_x>
  <cd_area_y>0.30</cd_area_y>
  <cd_area_z>0.30</cd_area_z>
  <max_force>5000.0</max_force>
</plugin>
```

Force model per world axis:

`F_i = 0.5 * rho * (Cd*A)_i * |v_current_i - v_vehicle_i| * (v_current_i - v_vehicle_i)`

## Build

```bash
source /opt/ros/jazzy/setup.bash
cd /home/carlos/dev/AUV/plugins/ocean_current_system
mkdir -p build && cd build
cmake ..
cmake --build . -j"$(nproc)"
```

Then expose both custom plugin directories:

```bash
export GZ_SIM_SYSTEM_PLUGIN_PATH=/home/carlos/dev/AUV/plugins/ocean_current_system/build:/home/carlos/dev/AUV/plugins/underwater_camera_system/build:${GZ_SIM_SYSTEM_PLUGIN_PATH:-}
```

Inspect current:

```bash
gz topic -e -t /ocean_current
```
