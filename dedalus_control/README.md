# dedalus_control

Path tracking for DEDALUS. One node, `pp_controller`, follows the reference path and publishes the steering angle and speed command.

The controllers were designed and tested first in Simulink (P&C repository), then on CARLA 0.9.16.

## Controllers

Selected with the `controller` parameter:

| Value | Law |
|---|---|
| `pure_pursuit` | look-ahead point at `L_d = k_v * v + L_0`, `delta = atan(2 L sin(alpha) / L_d)` |
| `stanley` | `delta = -e_psi - atan(k_s * e_f / v) + atan(L * kappa)`, with `e_f = e_y + L sin(e_psi)` |
| `lqr` | `delta = -K(v) [e_y; e_psi] + atan(L * kappa)`, gains `K(v)` from a lookup table on speed |

The speed command comes from a curvature-based profile along the path (lateral and longitudinal acceleration limits, `v_max`).

`src/lqr_ctrl/` is generated with Embedded Coder from `lqr_ctrl.slx` in the P&C repository. Do not edit it by hand: change the model and generate it again. The wheelbase is an input of the generated code, the gains are fixed in it.

## Topics

| Topic | Type | |
|---|---|---|
| `/estimation/odom` | `nav_msgs/Odometry` | in (pose and speed of the car) |
| `/planning/trajectory` | `nav_msgs/Path` | in (reference path, map frame) |
| `/control/cmd` | `ackermann_msgs/AckermannDriveStamped` | out (`steering_angle` [rad], `speed` [m/s]) |
| `/pc/debug` | `std_msgs/Float64MultiArray` | out, for plots: `[e_y, e_psi, v_ref, delta, v, s]` |

With no path or with odometry older than `odom_timeout` the node sends zero speed and straight wheels.

## Main parameters

All in `config/pp_params.yaml`, read at start-up.

| Parameter | Default | |
|---|---|---|
| `controller` | `pure_pursuit` | `pure_pursuit`, `stanley` or `lqr` |
| `wheelbase` | 3.005 | L [m], CARLA Tesla Model 3 |
| `delta_max` | 0.6 | steering limit [rad] |
| `rear_axle_offset` | 0.0 | odometry point to rear axle [m]; 0 when odometry is at `base_link` |
| `k_v`, `L_0` | 0.3, 3.0 | Pure Pursuit look-ahead |
| `k_s` | 2.0 | Stanley gain |
| `a_lat_max`, `a_long_acc`, `a_long_dec`, `v_max` | 2, 2, 3, 8 | speed profile |
| `s_obs` | 1e6 | position along the path of a stop point [m]; 1e6 = off |
| `odom_topic` | `/estimation/odom` | `/ground_truth/odom` only to compare |

## Build and run

From the workspace root (`/ws` in the container):

```bash
colcon build --symlink-install --packages-select dedalus_control
source install/setup.bash
ros2 launch dedalus_control control.launch.py controller:=stanley
```

Launch arguments: `controller`, `odom_topic`, `wheelbase`, `rear_axle_offset`.

## Conventions

As in the main README: SI units, `base_link` at the rear axle, positive to the left (steering, yaw, curvature, `e_y`), `e_psi` = vehicle heading - path heading.

## Results (CARLA and Simulink)

- Pure Pursuit on CARLA, Town10HD, 857 m loop with ground truth: e_y RMS 0.098 m, max 0.294 m.
- Simulink, 5 cm lateral noise: the three controllers stay within 0.06 m RMS up to 200 ms of perception delay; at 300 ms only Pure Pursuit is stable.

## Open points

- Message of `/planning/trajectory`: we propose `nav_msgs/Path`, which is what the node reads now.
- Stop: the distance will come from `dedalus_msgs/StopFlag` instead of the `s_obs` parameter.
- Stanley and LQR can also run directly on `/perception/lane` (`e_y`, `e_psi`, `kappa`).
