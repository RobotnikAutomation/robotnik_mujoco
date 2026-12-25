# Settings of the robots for MuJoCo

What the URDF of `robotnik_description` does not say and MuJoCo needs: gain and torque of the motors, reflected inertia, friction and options of the integrator. Also the controllers to start, all of them of ros2_controllers. The descriptions are used unmodified.

| Robot | Settings | Controllers |
|---|---|---|
| RB-Theron | [rbtheron.yaml](rbtheron.yaml) | [rbtheron_ros2_control.yaml](rbtheron_ros2_control.yaml) |
| RB-Kairos+ | [rbkairos_plus.yaml](rbkairos_plus.yaml) | [rbkairos_plus_ros2_control.yaml](rbkairos_plus_ros2_control.yaml) |

- `description`, `xacro_args`: the xacro to load, from `robotnik_description` (branch `jazzy-devel`). It also needs `robotnik_sensors`.
- `ros2_control`: files of parameters, controllers and names of their topics.
- `mujoco`: options and attributes, with the names of MJCF, for each joint and link of the URDF.
- `mesh_paths`: meshes to replace. MuJoCo does not take STL meshes of more than 200,000 triangles, and the one of the RealSense D435 in `robotnik_sensors` has 231,186. [models/common/d435.obj](../../models/common/d435.obj) is the same body in 20 triangles.

The benchmark of this repository does not read these files. The gains and the reflected inertias are estimates: they have not been compared with the real robots.
