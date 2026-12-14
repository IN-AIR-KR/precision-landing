# Grand Starex approximation

Primitive shapes approximate a normal-roof Grand Starex: 5.15 m long,
1.92 m wide, roof top 1.925 m above the ground. These are nominal exterior
dimensions, not a surveyed mesh. The flat roof landing surface is an assumed
2.4 x 1.5 m rectangle centered on the marker, fully inside the cabin roof
footprint (at least 0.1 m clearance to every edge). Real roof curvature, rails,
suspension, wheel rotation and aerodynamic interaction are not modeled.

The 0.9 m ID35 / 0.1 m ID228 marker lies at model-local z=1.928 m.
Its 1.1 m texture includes white margins and reuses the existing marker asset.
All marker models use the same non-metallic matte paper material (metalness 0,
roughness 1), so the white border does not merge with a brighter roof during
low-resolution detection.
Four tire collisions support the dynamic body; roof and body boxes provide
physical landing contact. Gazebo's VelocityControl prescribes straight motion.
The world names the vehicle `aruco_moving_target` to preserve command topics.

```bash
# macOS Gazebo, headless
SIM_WORLD=starex_moving ./docker/sitl/mac_gazebo.sh
# Linux container stack
SIM_WORLD=starex_moving ./docker/sitl/container.sh run
# After startup: target remains stationary until the flight test starts it.
./docker/sitl/container.sh test --height-above-target 5 --speed 8.333333333333334 --rear-approach-distance 15 --require-pad-landing
```

`--height-above-target` calculates takeoff travel from recorded Gazebo heights,
so 5 m means vehicle origin 5 m above the roof marker, not 5 m above takeoff.
Roof dimensions must be replaced with actual vehicle measurements for validation.
