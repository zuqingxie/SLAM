# Gazebo worlds

| World | Size | Description |
|-------|------|-------------|
| `phase_a_world.sdf` | ~12×11 m | Default arena for phase A tests |
| `odom_validation_world.sdf` | 46×3.6 m | Long corridor for odometry validation |
| `factory_50x30_world.sdf` | **50×30 m** | Large factory: main hall, top rooms, right section, corridor, pillars, racks, machines, pallets |
| `factory_50x100_world.sdf` | **50×100 m** | Very large factory: spine + cross corridors, stations, storage, dock |

## Gazebo floor grid looks too small?

The default 3D scene grid is only ~20×20 m. After launch, open the **Grid Config** panel (plugins list) and set e.g. **Horizontal cell count ≈ 120**, **Vertical ≈ 70**, **Cell length 1 m** so the grid covers a 50×100 m floor.

## Launch factory world (50×30 m)

```bash
cd /home/zuqingxie/NextRobotics/SLAM
source install/setup.bash
ros2 launch nr_amr_sim sim.launch.py world:=/path/to/install/nr_amr_sim/share/nr_amr_sim/worlds/factory_50x30_world.sdf
```

Or, from the workspace:

```bash
ros2 launch nr_amr_sim sim.launch.py world:=$(ros2 pkg prefix nr_amr_sim)/share/nr_amr_sim/worlds/factory_50x30_world.sdf
```
