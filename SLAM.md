# Kashif: SLAM Toolbox

## 1. What is it?

Kashif uses **2D LiDAR, pose-graph SLAM through SLAM Toolbox in online asynchronous mapping mode**, running on ROS 2 Jazzy. This identifies the implementation already present in the repository's full rover and simulation launch files.

SLAM estimates the rover's pose while building a map. Kashif produces a 2D occupancy grid for Nav2 and maintains a pose graph internally. Mapping, path planning and motor control are separate functions.

## 2. How does it work?

1. The RPLIDAR supplies `sensor_msgs/LaserScan` on `/scan`, in `laser_link`.
2. Wheel encoders provide wheel odometry; the EKF combines velocity information with IMU angular velocity and publishes `odom -> base_link`.
3. SLAM Toolbox uses timestamped TF and scan matching to estimate poses and add constraints between scans.
4. Recognizing a revisited place adds loop-closure constraints. The configured Ceres solver optimizes the pose graph to reduce inconsistency.
5. SLAM publishes `/map` and `map -> odom`. Nav2 uses the map and pose to plan and control movement.

The complete TF chain is `map -> odom -> base_link -> laser_link`. SLAM consumes odometry through TF; publishing an odometry topic alone is insufficient. Robot state publisher supplies the fixed sensor transform. Only one node should own each transform.

### Run the existing complete system

After following the root README's installation/build instructions and sourcing ROS plus the workspace:

```bash
# Real rover: sensors, EKF, SLAM, Nav2 and exploration.
ros2 launch rover_bringup rover.launch.py gui:=false

# Alternatively, Gazebo with simulation time:
ros2 launch rover_bringup sim.launch.py
```

### Run SLAM alone

Use this when a separate bringup or recorded dataset already provides scans and the required transforms. It starts no motor driver, navigation stack or sensor driver. Do not run it alongside either complete launch, which already starts SLAM.

```bash
ros2 launch rover_bringup slam.launch.py

# For a simulation or bag replay publishing /clock:
ros2 launch rover_bringup slam.launch.py use_sim_time:=true

# To use a separately tuned configuration:
ros2 launch rover_bringup slam.launch.py slam_params_file:=/absolute/path/rover_config.yaml
```

The launch includes the upstream lifecycle-aware asynchronous launch with automatic activation. All three entry points use the same `slam_toolbox` section in `config/rover_config.yaml`; standalone launch defaults to real time.

### Check operation and save results

```bash
ros2 lifecycle get /slam_toolbox
ros2 topic hz /scan
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo base_link laser_link
ros2 run tf2_ros tf2_echo map odom
ros2 topic info /map --verbose
```

SLAM should be active. With valid scans and TF, RViz should show a map aligned with the scans. Topic existence alone does not establish mapping accuracy. On a repeatable route, inspect wall alignment and loop closure before relying on the map.

Save an occupancy map for navigation (choose an existing writable output directory):

```bash
ros2 run nav2_map_server map_saver_cli -f /absolute/path/maps/kashif
```

For future continued mapping, also serialize the pose graph; an occupancy image/YAML is not a resumable pose graph:

```bash
ros2 service call /slam_toolbox/serialize_map slam_toolbox/srv/SerializePoseGraph "{filename: '/absolute/path/maps/kashif_posegraph'}"
```

Check service success and generated files. The serialization path is on the computer running SLAM. Loading a saved graph or configuring saved-map localization is a separate operation, not enabled by these mapping launches.

## 3. Types, pros and cons, choice and trade-offs

| Option | Advantages | Costs / limitations |
|---|---|---|
| 2D LiDAR SLAM (Kashif) | Direct planar range measurements; less dependent on illumination; suitable floor-map output | Cannot represent all 3D obstacles, stairs or terrain; sparse/repetitive geometry can cause ambiguity |
| Camera-based SLAM | Rich visual information; potentially inexpensive sensors | Sensitive to texture, lighting and motion blur; monocular scale needs additional information |
| 3D LiDAR SLAM | Represents geometry at different heights and uneven terrain | Higher sensor/data/processing cost for comparable coverage |
| Online asynchronous SLAM Toolbox (Kashif) | Processes scans as they arrive with a small queue; limits scan backlog | Can drop scans under load; processing every recorded scan is not guaranteed |
| Online synchronous SLAM Toolbox | Queues scans for sequential processing; useful when retaining scan history matters | Processing can lag behind acquisition if compute is insufficient |
| Localization against an existing map | Reuses a validated map without ordinary ongoing map building | Needs a suitable existing map and initialization; is not the current mapping mode |

The sensor categories and operating modes are different classification axes: Kashif is both **2D LiDAR-based** and **online asynchronous**.

### Why this choice fits Kashif

The repository targets a Raspberry Pi indoor differential-drive rover with an RPLIDAR and Nav2. A planar occupancy map matches that design, and asynchronous operation with a queue of one favors current observations over an expanding processing backlog. Loop closure can correct accumulated drift. These are engineering reasons supporting the existing implementation, not a record of an independently verified original design decision or a benchmark proving it is the best algorithm.

### Current configuration trade-offs

| Setting | Current value | Trade-off |
|---|---|---|
| Grid resolution | 0.05 m | Finer cells can represent smaller details but increase map size and processing |
| Laser range cap | 8.0 m | Limits distant data used in map rasterization; verify useful range in the actual room |
| Minimum travel distance / heading | 0.1 m / 0.1 rad | Smaller thresholds can add more scan poses and computation; selection is subject to implementation gating |
| Scan queue size | 1 | Bounds pending scans but permits scan loss under overload |
| Map update interval | 2.0 s | Reduces grid publication work at the cost of slower visible map updates |
| TF publish period | 0.02 s | Frequent pose correction availability with additional publication overhead |
| Loop closing | Enabled | Reduces accumulated inconsistency when matches are correct; ambiguous geometry can cause false matches |

The existing numeric tuning is preserved. These values are a starting configuration, not universal optimal settings. Sensor placement, timestamp alignment, wheel calibration, scan quality and available compute determine real performance.

### Validation limits

The root `VERIFICATION.md` and historical logs describe earlier full-stack tests. This addition needs a fresh runtime check on a Jazzy installation with SLAM Toolbox and the rover dependencies, followed by recorded-data or robot testing. Static validation and package-build results for this update are recorded in `verification/slam-update.txt`. No physical mapping accuracy claim is made.

### Upstream reference

[SLAM Toolbox documentation and source](https://github.com/SteveMacenski/slam_toolbox) and [asynchronous lifecycle launch](https://github.com/SteveMacenski/slam_toolbox/blob/ros2/launch/online_async_launch.py).
