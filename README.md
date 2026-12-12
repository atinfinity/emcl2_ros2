# emcl2_ros2: mcl with expansion resetting (version 2)

[![test](https://github.com/atinfinity/emcl2_ros2/actions/workflows/test.yml/badge.svg?branch=jazzy)](https://github.com/atinfinity/emcl2_ros2/actions/workflows/test.yml)

Emcl is an alternative Monte Carlo localization (MCL) package to amcl (http://wiki.ros.org/amcl). Differently from amcl, KLD-sampling and adaptive MCL are not implemented. Instead, the expansion resetting and other features are implemented[^1][^2].

This package is ROS 2 version of [ryuichiueda/emcl2](https://github.com/ryuichiueda/emcl2). 

## ROS 2 version 

* ROS 2 Jazzy Jalisco

## quick start

### Install & Build
```
mkdir -p ros2_ws/src && cd ros2_ws
git clone https://github.com/atinfinity/emcl2_ros2.git ./src/emcl2_ros2
rosdep update
rosdep install -y --from-paths src --ignore-src --rosdistro $ROS_DISTRO
sudo apt install -y ros-$ROS_DISTRO-navigation2 ros-$ROS_DISTRO-nav2-bringup ros-$ROS_DISTRO-nav2-minimal-tb3-sim
colcon build --symlink-install --cmake-args -DCMAKE_BUILD_TYPE=Release
source install/setup.bash
```

### Try emcl2 in simulator

The demo uses the `tb3_sandbox` world from [`nav2_minimal_tb3_sim`](https://github.com/ros-navigation/nav2_minimal_turtlebot_simulation/tree/jazzy/nav2_minimal_tb3_sim). Run each command in a separate terminal (source `install/setup.bash` in every terminal first) and wait for Gazebo to finish initializing before starting the others. You can also use `./test/demo.bash`, in which the following procedure is written.

```
# 1. Gazebo simulator (world + TurtleBot3 + robot_state_publisher)
ros2 launch emcl2 sim.launch.py

# 2. RViz (emcl2 config: shows the robot model and particle cloud)
ros2 launch nav2_bringup rviz_launch.py rviz_config:=$(ros2 pkg prefix --share emcl2)/rviz/emcl2.rviz

# 3. emcl2 (localization; replaces amcl)
ros2 launch emcl2 emcl2.launch.py params_file:=$(ros2 pkg prefix --share emcl2)/config/emcl2_quick_start.param.yaml map:=$(ros2 pkg prefix --share nav2_bringup)/maps/tb3_sandbox.yaml use_sim_time:=true

# 4. Navigation (without localization; emcl2 provides the map->odom transform)
ros2 launch nav2_bringup navigation_launch.py use_sim_time:=true
```

## demo

![emcl2 demo](media/emcl2_demo.gif)

emcl2 localizing a TurtleBot3 driven by Nav2 through the `tb3_sandbox` world in Gazebo. The green arrows are the particle cloud and the red points are the laser scan aligned with the map.

## Nodes

### emcl2_node

`emcl2_node` is a managed [lifecycle](https://design.ros2.org/articles/node_lifecycle.html) node (like `nav2_amcl`): it is inactive until a lifecycle manager configures and activates it, so `emcl2.launch.py` runs it under `nav2_lifecycle_manager` (`autostart: True`). It is also a composable component (`emcl2::EMcl2Node`) that can be loaded into a component container, and it bonds with the lifecycle manager while active.

This node calculates the alpha value with a different algorithm than `emcl_node` in [ryuichiueda/emcl](https://github.com/ryuichiueda/emcl). This node counts the particles that make lasers penetrate occupancy cells. Specifically, this node chooses some particles at a rate of `extraction_rate` and checks each of them with the following procedure:

* maps a set of laser scan on the occupancy grid map based on the pose of the particle
* judges the pose of the particle as wrong if consecutive sampled lasers (every `scan_increment`-th beam, with no invalid or non-penetrating sampled beam in between) penetrate occupancy grids over an angular span of at least `range_threshold`[rad], measured between the first and last beam of the run

If the rate of the wrong particles is greater than `alpha_threshold`, the node invokes a reset. 

This node also has a sensor resetting algorithm. When `sensor_reset` is true, a particle with laser penetration is dragged back from occupied cells. 

#### Subscribed Topics 

| Name        | Type                                    | Description                       | 
| :---------- | :-------------------------------------- | :-------------------------------- | 
| `map`         | [`nav_msgs/OccupancyGrid`](http://docs.ros.org/en/noetic/api/nav_msgs/html/msg/OccupancyGrid.html)                  | occupancy grid map                | 
| `scan`        | [`sensor_msgs/LaserScan`](http://docs.ros.org/en/melodic/api/sensor_msgs/html/msg/LaserScan.html)                   | laser scans                       | 
| `tf`          | [`tf/tfMessage`](http://docs.ros.org/en/noetic/api/tf/html/msg/tfMessage.html)                            | transforms                        | 
| `initialpose` | [`geometry_msgs/PoseWithCovarianceStamped`](http://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/PoseWithCovarianceStamped.html) | pose of particles for replacement. The particles are sampled from the pose and its `x`, `y`, `yaw` covariance (the 3x3 block over x, y, yaw, i.e. indices 0, 1, 5, 6, 7, 11, 30, 31, 35 of the 6x6 matrix). An all-zero covariance places every particle at the pose. rviz's `2D Pose Estimate` sends a non-zero covariance, so the particles are spread around the clicked pose; a covariance that is not finite, symmetric and positive semi-definite is ignored with a warning | 

#### Published Topics

| Name          | Type                                    | Description                                                                             | 
| ------------- | --------------------------------------- | --------------------------------------------------------------------------------------- | 
| `mcl_pose`      | [`geometry_msgs/PoseWithCovarianceStamped`](http://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/PoseWithCovarianceStamped.html) | the mean pose of the particles with covariance, stamped with the scan used for the estimate | 
| `particlecloud` | [`geometry_msgs/PoseArray`](http://docs.ros.org/en/noetic/api/geometry_msgs/html/msg/PoseArray.html)                 | poses of the particles                                                                  | 
| `particle_cloud` | [`nav2_msgs/ParticleCloud`](https://docs.ros.org/en/jazzy/p/nav2_msgs/interfaces/msg/ParticleCloud.html)                 | poses and weights of the particles (compatible with the nav2 RViz plugin)               | 
| `tf`            | [`tf/tfMessage`](http://docs.ros.org/en/noetic/api/tf/html/msg/tfMessage.html)                            | the transform from odom (which can be remapped via the odom_frame_id parameter) to map | 
| `alpha`         | [`std_msgs/Float32`](http://docs.ros.org/en/noetic/api/std_msgs/html/msg/Float32.html)                        | marginal likelihood of particles after sensor update                                    | 

#### Services

| Name          | Type   | Description   |
| ------------- | ------ | ------------- |
| `global_localization` | [`std_srvs/Empty`](https://docs.ros.org/en/jazzy/p/std_srvs/interfaces/srv/Empty.html) | scatter the particles uniformly over the free space of the map (global localization) |
| `reinitialize_global_localization` | [`std_srvs/Empty`](https://docs.ros.org/en/jazzy/p/std_srvs/interfaces/srv/Empty.html) | same as `global_localization`; provided under the name used by `nav2_amcl` |
| `request_nomotion_update` | [`std_srvs/Empty`](https://docs.ros.org/en/jazzy/p/std_srvs/interfaces/srv/Empty.html) | force one more sensor update on the latest scan without waiting for motion |
| `set_initial_pose` | [`nav2_msgs/SetInitialPose`](https://docs.ros.org/en/jazzy/p/nav2_msgs/interfaces/srv/SetInitialPose.html) | (re)initialize the particles at the given pose, like publishing to `initialpose` (the covariance is used the same way) |

#### Parameters

| Name                          | Type    | Default    | Description                                                        |
|-------------------------------|---------|------------|--------------------------------------------------------------------|
| `num_particles`                | `int`     | 500       | number of particles                                                |
| `odom_frame_id`                | `string`  | "odom"     | the frame for odometry                                             |
| `footprint_frame_id`           | `string`  | "base_footprint" | the frame of the localized robot's base                    |
| `base_frame_id`                | `string`  | "base_link" | the frame of the robot's base. It is used for calculating the position and orientation of the LiDAR |
| `global_frame_id`              | `string`  | "map"      | the frame for localization                                         |
| `tf_broadcast`                 | `bool`    | true       | whether to publish the `map -> odom` transform. Set it to false when another node publishes it; `mcl_pose` and the particles are still published |
| `initial_pose_x`               | `double`  | 0.0 [m]    | initial x coordinate of particles                                  |
| `initial_pose_y`               | `double`  | 0.0 [m]    | initial y coordinate of particles                                  |
| `initial_pose_a`               | `double`  | 0.0 [rad]  | initial yaw coordinate of particles                                |
| `initial_cov_xx`               | `double`  | 0.0 [m^2]  | variance (not standard deviation) of the initial x; particles are sampled around the initial pose, and all three at 0 gives the single-point placement |
| `initial_cov_yy`               | `double`  | 0.0 [m^2]  | variance of the initial y                                          |
| `initial_cov_aa`               | `double`  | 0.0 [rad^2] | variance of the initial yaw                                       |
| `odom_fw_dev_per_fw`           | `double`  | 0.19 [m/m] | standard deviation of forward motion noise by forward motion       |
| `odom_fw_dev_per_rot`          | `double`  | 0.0001 [m/rad] | standard deviation of forward motion noise by rotational motion |
| `odom_rot_dev_per_fw`          | `double`  | 0.13 [rad/m] | standard deviation of rotational motion noise by forward motion  |
| `odom_rot_dev_per_rot`         | `double`  | 0.2 [rad/rad] | standard deviation of rotational motion noise by rotational motion |
| `laser_likelihood_max_dist`    | `double`  | 0.2 meters | maximum distance to inflate occupied cells on the likelihood field map |
| `scan_increment`               | `int`     | 1          | increment number when beams are picked from their sequence         |
| `alpha_threshold`              | `double`  | 0.5        | threshold of the alpha value for expansion resetting               |
| `open_space_threshold`         | `double`  | 0.05       | threshold of the valid beam rate for expansion resetting           |
| `expansion_radius_position`    | `double`  | 0.1 [m]    | maximum change of the position on the xy-plane when the reset replaces a particle |
| `expansion_radius_orientation` | `double`  | 0.2 [rad]  | maximum change of the yaw angle when the reset replaces a particle |
| `extraction_rate`              | `double`  | 0.1        | rate of particles that are checked by the node                     |
| `range_threshold`              | `double`  | 0.3 [rad]  | threshold of the angular span of consecutive penetrating lasers    |
| `sensor_reset`                 | `bool`    | true       | flag for sensor resettings                                         |
| `enable_expansion_resetting`   | `bool`    | true       | flag to enable/disable expansion resetting; when set to false, the expansion reset is skipped even if alpha falls below alpha_threshold |
| `expansion_reset_escalation_count` | `int` | 0 | after this many consecutive scans with an expansion reset, each further expansion reset also replaces 10% of the particles (evenly spaced indices) with uniform samples over the free space, until a scan without a reset; counting is off during global localization and restarts after `/initialpose` or global localization. On a map with fewer free cells than that, fewer particles are replaced. 0 disables it. In the wrong-initial-pose recovery test, 25 cut the median time to converge from about 38 s to 3–6 s. No difference in the success rate could be measured (12/20 against 6/10 for 0, and 23/30 against 6/10 in a later run). The failed runs with 25 mostly stopped at the true pose rotated 180° about the map origin. The test map looks almost the same after that rotation, so the injected samples likely reach either pose. Using likelihood exponent 1 while injecting avoided that pose in the test (30/30), but it made tracking about four times worse when an expansion reset fires on every scan, so it is not used (#102). |
| `reset_weight_after_resampling` | `bool`   | true       | reset every particle weight to 1/N after resampling, so the posterior is carried by the particle density only; `weight` in `particle_cloud` becomes a constant 1/N |
| `likelihood_exponent`          | `double`  | 6.0        | exponent k applied to the per-particle likelihood ratio (L_i / L_max)^k in the sensor update; values <= 0 fall back to 1.0 with a warning. Use k != 1 together with `reset_weight_after_resampling: true`, because without the reset the weight sum can fall below the 1e-6 threshold and trigger a full weight reset |
| `global_localization_converged_stddev` | `double` | 0.3 [m] | after a global localization (`simpleReset`), the likelihood exponent is forced to 1 until the position spread sqrt(var_x + var_y) of all particles falls below this value; then `likelihood_exponent` applies. Values <= 0 disable this (the exponent is always `likelihood_exponent`). No effect while `likelihood_exponent` is 1.0 |

> [!NOTE]
> The defaults of `reset_weight_after_resampling` (`false` → `true`) and `likelihood_exponent` (`1.0` → `6.0`) changed. Nodes that do not set them, or that use the bundled `config/*.param.yaml`, now behave differently. In particular, `weight` in `particle_cloud` is always 1/N. To get the earlier behaviour back, set **both** `reset_weight_after_resampling: false` and `likelihood_exponent: 1.0`. Setting only `likelihood_exponent: 1.0` leaves the weight reset on, so it does not restore the earlier behaviour.



The followings have never been implemented yet.

| Name              | Type   | Default          | Description                                               |
|-------------------|--------|------------------|-----------------------------------------------------------|
| `laser_min_range`  | `double` | 0.0 [m]          | threshold for discarding scans whose ranges are smaller than this value |
| `laser_max_range`  | `double` | 100000000.0 [m]  | threshold for discarding scans whose ranges are larger than this value  |

## To do

* Fix a bug that caused particles to survive

## citation

[^1]: R. Ueda: "[Syokai Kakuritsu Robotics (lecture note on probabilistic robotics)](https://www.amazon.co.jp/dp/B082SN3VTD)," Kodansya, 2019.

[^2]: R. Ueda, T. Arai, K. Sakamoto, T. Kikuchi, S. Kamiya: Expansion resetting for recovery from fatal error in Monte Carlo localization - comparison with sensor resetting methods, IEEE/RSJ IROS, pp.2481-2486, 2004. 
