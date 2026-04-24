<!--
SPDX-FileCopyrightText: 2026 Michael Wimble
SPDX-License-Identifier: Apache-2.0
-->

# ROS 2 Skills Search Catalog

This catalog is intentionally stored in a standard repository path so GitHub search can index ROS 2 skill names, synonyms, and descriptions even when skill consumers load content from special skill directories.

Search phrases this repository targets include: ROS2 skills, ROS 2 Copilot skills, Nav2 skills, AMCL tuning, MPPI controller tuning, behavior tree ROS2, SLAM Toolbox, robot_localization EKF, Gazebo Harmonic ROS 2, and ros2 navigation tuning.

## Skills

### Action Server Client

- Skill folder: [action-server-client](../action-server-client/SKILL.md)
- Skill key: action-server-client
- Search aliases: ROS2 action server client, ROS 2 action server client, nav2 action server client, robotics action server client
- Description: Implement ROS 2 action servers and clients. Use when creating long-running tasks with feedback and cancellation support.

### AMCL Tuning Guide — Adaptive Monte Carlo Localization

- Skill folder: [amcl-tuning](../amcl-tuning/SKILL.md)
- Skill key: amcl-tuning
- Search aliases: ROS2 amcl tuning, ROS 2 amcl tuning, nav2 amcl tuning, robotics amcl tuning
- Description: Tune AMCL particle filter localization. Use when adjusting alpha1-5 motion model, min/max_particles, laser_model_type, or recovery parameters.

### Visual Anomaly Detection for Patrol Robots

- Skill folder: [anomaly-detection-vision](../anomaly-detection-vision/SKILL.md)
- Skill key: anomaly-detection-vision
- Search aliases: ROS2 anomaly detection vision, ROS 2 anomaly detection vision, nav2 anomaly detection vision, robotics anomaly detection vision
- Description: Implement visual anomaly detection. Use when detecting changes in a scene, monitoring for unusual objects, or security surveillance.

### AssistedTeleop Behavior

- Skill folder: [assisted-teleop](../assisted-teleop/SKILL.md)
- Skill key: assisted-teleop
- Search aliases: ROS2 assisted teleop, ROS 2 assisted teleop, nav2 assisted teleop, robotics assisted teleop
- Description: Configure Nav2 assisted teleop behavior. Use when blending manual joystick control with autonomous obstacle avoidance.

### BackUp Recovery Behavior

- Skill folder: [backup-behavior](../backup-behavior/SKILL.md)
- Skill key: backup-behavior
- Search aliases: ROS2 backup behavior, ROS 2 backup behavior, nav2 backup behavior, robotics backup behavior
- Description: Configure Nav2 backup recovery behavior. Use when tuning backup_dist, backup_speed, or reverse motion for stuck recovery.

### Battery Performance Analysis for Robots

- Skill folder: [battery-data-analysis](../battery-data-analysis/SKILL.md)
- Skill key: battery-data-analysis
- Search aliases: ROS2 battery data analysis, ROS 2 battery data analysis, nav2 battery data analysis, robotics battery data analysis
- Description: Analyze robot battery performance data. Use when plotting discharge curves, current histograms, or estimating state of health.

### Battery Voltage and Current Monitoring for ROS 2 Robots

- Skill folder: [battery-monitoring](../battery-monitoring/SKILL.md)
- Skill key: battery-monitoring
- Search aliases: ROS2 battery monitoring, ROS 2 battery monitoring, nav2 battery monitoring, robotics battery monitoring
- Description: Monitor robot battery state. Use when reading voltage/current via ADC, publishing BatteryState, or estimating state of charge.

### Behavior Server

- Skill folder: [behavior-server](../behavior-server/SKILL.md)
- Skill key: behavior-server
- Search aliases: ROS2 behavior server, ROS 2 behavior server, nav2 behavior server, robotics behavior server
- Description: Configure Nav2 behavior server. Use when setting up recovery behaviors, spin, backup, wait, or custom behavior plugins.

### Nav2 Built-in Action BT Nodes

- Skill folder: [bt-action-nodes-nav2](../bt-action-nodes-nav2/SKILL.md)
- Skill key: bt-action-nodes-nav2
- Search aliases: ROS2 bt action nodes nav2, ROS 2 bt action nodes nav2, nav2 bt action nodes nav2, robotics bt action nodes nav2
- Description: Use Nav2 BT action nodes. Use when adding NavigateToPose, ComputePathToPose, FollowPath, Spin, BackUp, Wait, or ClearCostmap actions.

### Blackboard Patterns and Data Flow

- Skill folder: [bt-blackboard-patterns](../bt-blackboard-patterns/SKILL.md)
- Skill key: bt-blackboard-patterns
- Search aliases: ROS2 bt blackboard patterns, ROS 2 bt blackboard patterns, nav2 bt blackboard patterns, robotics bt blackboard patterns
- Description: Use BT blackboard for data sharing. Use when passing goals, paths, or state between BT nodes via the blackboard.

### Nav2 Built-in Condition BT Nodes

- Skill folder: [bt-condition-nodes-nav2](../bt-condition-nodes-nav2/SKILL.md)
- Skill key: bt-condition-nodes-nav2
- Search aliases: ROS2 bt condition nodes nav2, ROS 2 bt condition nodes nav2, nav2 bt condition nodes nav2, robotics bt condition nodes nav2
- Description: Use Nav2 BT condition nodes. Use when checking GoalReached, GoalUpdated, IsBatteryLow, TimeExpired, or IsPathValid conditions.

### BT Control Nodes — Execution Flow in Detail

- Skill folder: [bt-control-nodes](../bt-control-nodes/SKILL.md)
- Skill key: bt-control-nodes
- Search aliases: ROS2 bt control nodes, ROS 2 bt control nodes, nav2 bt control nodes, robotics bt control nodes
- Description: Use BT control flow nodes. Use when choosing between Sequence, Fallback, Parallel, ReactiveFallback, ReactiveSequence, or RoundRobin.

### BT Decorator Nodes

- Skill folder: [bt-decorator-nodes](../bt-decorator-nodes/SKILL.md)
- Skill key: bt-decorator-nodes
- Search aliases: ROS2 bt decorator nodes, ROS 2 bt decorator nodes, nav2 bt decorator nodes, robotics bt decorator nodes
- Description: Use BT decorator nodes. Use when adding RateController, SpeedController, RecoveryNode, SingleChild, or timeout decorators.

### BT Logging and Replay

- Skill folder: [bt-logging-and-replay](../bt-logging-and-replay/SKILL.md)
- Skill key: bt-logging-and-replay
- Search aliases: ROS2 bt logging and replay, ROS 2 bt logging and replay, nav2 bt logging and replay, robotics bt logging and replay
- Description: Log and replay behavior tree execution. Use when recording BT traces, analyzing failure sequences, or debugging BT logic.

### BT Sub-Tree Composition

- Skill folder: [bt-subtree-composition](../bt-subtree-composition/SKILL.md)
- Skill key: bt-subtree-composition
- Search aliases: ROS2 bt subtree composition, ROS 2 bt subtree composition, nav2 bt subtree composition, robotics bt subtree composition
- Description: Compose BT subtrees. Use when breaking large behavior trees into reusable SubTree includes.

### BehaviorTree.CPP v4 XML Fundamentals

- Skill folder: [bt-xml-fundamentals](../bt-xml-fundamentals/SKILL.md)
- Skill key: bt-xml-fundamentals
- Search aliases: ROS2 bt xml fundamentals, ROS 2 bt xml fundamentals, nav2 bt xml fundamentals, robotics bt xml fundamentals
- Description: Write Nav2 behavior tree XML files. Use when creating BT XML, understanding tick flow, or using BehaviorTree.CPP v4 syntax.

### Camera Calibration

- Skill folder: [camera-calibration](../camera-calibration/SKILL.md)
- Skill key: camera-calibration
- Search aliases: ROS2 camera calibration, ROS 2 camera calibration, nav2 camera calibration, robotics camera calibration
- Description: Calibrate cameras for ROS 2. Use when computing intrinsics, generating calibration YAML, or stereo calibration.

### Google Cartographer Tuning for ROS 2

- Skill folder: [cartographer-tuning](../cartographer-tuning/SKILL.md)
- Skill key: cartographer-tuning
- Search aliases: ROS2 cartographer tuning, ROS 2 cartographer tuning, nav2 cartographer tuning, robotics cartographer tuning
- Description: Tune Google Cartographer for ROS 2. Use when configuring 2D SLAM, setting submaps, scan matching, motion filter, or loop closure parameters.

### Colcon Workspace Management

- Skill folder: [colcon-workspace](../colcon-workspace/SKILL.md)
- Skill key: colcon-workspace
- Search aliases: ROS2 colcon workspace, ROS 2 colcon workspace, nav2 colcon workspace, robotics colcon workspace
- Description: Manage ROS 2 colcon workspaces. Use when building with colcon, using --symlink-install, selective builds, or workspace overlays.

### Collision Geometry Best Practices

- Skill folder: [collision-geometry](../collision-geometry/SKILL.md)
- Skill key: collision-geometry
- Search aliases: ROS2 collision geometry, ROS 2 collision geometry, nav2 collision geometry, robotics collision geometry
- Description: Design URDF collision geometry. Use when simplifying collision shapes, combining primitives, or matching Nav2 footprint to URDF.

### Collision Monitor

- Skill folder: [collision-monitor](../collision-monitor/SKILL.md)
- Skill key: collision-monitor
- Search aliases: ROS2 collision monitor, ROS 2 collision monitor, nav2 collision monitor, robotics collision monitor
- Description: Configure Nav2 collision monitor. Use when adding safety polygons, setting stop/slowdown zones, or VL53L0X range sensor integration.

### Component Composition

- Skill folder: [component-composition](../component-composition/SKILL.md)
- Skill key: component-composition
- Search aliases: ROS2 component composition, ROS 2 component composition, nav2 component composition, robotics component composition
- Description: Use ROS 2 component composition. Use when loading multiple nodes in a single process for zero-copy transport.

### Controller Comparison — MPPI vs DWB vs RPP

- Skill folder: [controller-comparison](../controller-comparison/SKILL.md)
- Skill key: controller-comparison
- Search aliases: ROS2 controller comparison, ROS 2 controller comparison, nav2 controller comparison, robotics controller comparison
- Description: Compare Nav2 controllers (MPPI, DWB, RPP, Graceful). Use when choosing a local controller for your robot type and use case.

### Controller Frequency and Timing Tuning

- Skill folder: [controller-frequency-tuning](../controller-frequency-tuning/SKILL.md)
- Skill key: controller-frequency-tuning
- Search aliases: ROS2 controller frequency tuning, ROS 2 controller frequency tuning, nav2 controller frequency tuning, robotics controller frequency tuning
- Description: Tune Nav2 controller server frequency. Use when adjusting controller_frequency, balancing CPU load, or diagnosing stale velocity commands.

### Coordinate Frames and TF for Navigation

- Skill folder: [coordinate-frames-and-tf](../coordinate-frames-and-tf/SKILL.md)
- Skill key: coordinate-frames-and-tf
- Search aliases: ROS2 coordinate frames and tf, ROS 2 coordinate frames and tf, nav2 coordinate frames and tf, robotics coordinate frames and tf
- Description: Understand ROS 2 coordinate frames (REP 105). Use when working with map, odom, base_link, base_footprint, or sensor frames.

### Costmap Architecture & Layer Processing Order

- Skill folder: [costmap-architecture](../costmap-architecture/SKILL.md)
- Skill key: costmap-architecture
- Search aliases: ROS2 costmap architecture, ROS 2 costmap architecture, nav2 costmap architecture, robotics costmap architecture
- Description: Understand Nav2 costmap architecture and layer ordering. Use when configuring costmap plugins list (ORDER DEPENDENT), observation_sources, or master costmap.

### Costmap Filter Infrastructure

- Skill folder: [costmap-filters](../costmap-filters/SKILL.md)
- Skill key: costmap-filters
- Search aliases: ROS2 costmap filters, ROS 2 costmap filters, nav2 costmap filters, robotics costmap filters
- Description: Configure Nav2 costmap filters. Use when applying keepout zones, speed limits, or preferred lanes via filter masks.

### Cpp Node Boilerplate

- Skill folder: [cpp-node-boilerplate](../cpp-node-boilerplate/SKILL.md)
- Skill key: cpp-node-boilerplate
- Search aliases: ROS2 cpp node boilerplate, ROS 2 cpp node boilerplate, nav2 cpp node boilerplate, robotics cpp node boilerplate
- Description: Create ROS 2 C++ rclcpp nodes. Use when writing a new C++ node, subscriber, publisher, or timer callback.

### Cross-Compiling ROS 2 for ARM Targets

- Skill folder: [cross-compilation](../cross-compilation/SKILL.md)
- Skill key: cross-compilation
- Search aliases: ROS2 cross compilation, ROS 2 cross compilation, nav2 cross compilation, robotics cross compilation
- Description: Cross-compile ROS 2 for ARM. Use when building for Raspberry Pi, Jetson, or using Docker multi-arch with QEMU.

### Writing a Custom Behavior Plugin

- Skill folder: [custom-behavior-plugin](../custom-behavior-plugin/SKILL.md)
- Skill key: custom-behavior-plugin
- Search aliases: ROS2 custom behavior plugin, ROS 2 custom behavior plugin, nav2 custom behavior plugin, robotics custom behavior plugin
- Description: Create a custom Nav2 behavior plugin. Use when implementing a new recovery behavior inheriting from nav2_core::Behavior.

### Writing Custom C++ BT Action Nodes for ROS 2

- Skill folder: [custom-bt-action-cpp](../custom-bt-action-cpp/SKILL.md)
- Skill key: custom-bt-action-cpp
- Search aliases: ROS2 custom bt action cpp, ROS 2 custom bt action cpp, nav2 custom bt action cpp, robotics custom bt action cpp
- Description: Create custom BT action nodes in C++. Use when implementing new BehaviorTree.CPP action plugins for Nav2.

### Custom BT Action Nodes in Python

- Skill folder: [custom-bt-action-python](../custom-bt-action-python/SKILL.md)
- Skill key: custom-bt-action-python
- Search aliases: ROS2 custom bt action python, ROS 2 custom bt action python, nav2 custom bt action python, robotics custom bt action python
- Description: Create custom BT action nodes in Python. Use when implementing BT nodes using py_trees or Python BT plugins.

### Writing Custom C++ BT Condition Nodes

- Skill folder: [custom-bt-condition-cpp](../custom-bt-condition-cpp/SKILL.md)
- Skill key: custom-bt-condition-cpp
- Search aliases: ROS2 custom bt condition cpp, ROS 2 custom bt condition cpp, nav2 custom bt condition cpp, robotics custom bt condition cpp
- Description: Create custom BT condition nodes in C++. Use when implementing new BehaviorTree.CPP condition plugins.

### Custom Controller Plugin Development

- Skill folder: [custom-controller-plugin](../custom-controller-plugin/SKILL.md)
- Skill key: custom-controller-plugin
- Search aliases: ROS2 custom controller plugin, ROS 2 custom controller plugin, nav2 custom controller plugin, robotics custom controller plugin
- Description: Create a custom Nav2 controller plugin. Use when implementing a new local controller inheriting from nav2_core::Controller.

### Custom Interfaces

- Skill folder: [custom-interfaces](../custom-interfaces/SKILL.md)
- Skill key: custom-interfaces
- Search aliases: ROS2 custom interfaces, ROS 2 custom interfaces, nav2 custom interfaces, robotics custom interfaces
- Description: Define custom ROS 2 messages, services, and actions. Use when creating .msg, .srv, .action files or an _interfaces package.

### Custom Planner Plugin

- Skill folder: [custom-planner-plugin](../custom-planner-plugin/SKILL.md)
- Skill key: custom-planner-plugin
- Search aliases: ROS2 custom planner plugin, ROS 2 custom planner plugin, nav2 custom planner plugin, robotics custom planner plugin
- Description: Create a custom Nav2 planner plugin. Use when implementing a new global planner inheriting from nav2_core::GlobalPlanner.

### Creating Custom RViz Overlay Displays

- Skill folder: [custom-rviz-overlay](../custom-rviz-overlay/SKILL.md)
- Skill key: custom-rviz-overlay
- Search aliases: ROS2 custom rviz overlay, ROS 2 custom rviz overlay, nav2 custom rviz overlay, robotics custom rviz overlay
- Description: Create custom RViz overlay displays. Use when showing battery status, velocity, or navigation state as 2D overlays in RViz.

### DenoiseLayer

- Skill folder: [denoise-layer](../denoise-layer/SKILL.md)
- Skill key: denoise-layer
- Search aliases: ROS2 denoise layer, ROS 2 denoise layer, nav2 denoise layer, robotics denoise layer
- Description: Configure Nav2 denoise costmap layer. Use when filtering spurious single-cell obstacles or noise in the costmap.

### Depth Camera Pipeline

- Skill folder: [depth-camera-pipeline](../depth-camera-pipeline/SKILL.md)
- Skill key: depth-camera-pipeline
- Search aliases: ROS2 depth camera pipeline, ROS 2 depth camera pipeline, nav2 depth camera pipeline, robotics depth camera pipeline
- Description: Set up depth camera processing pipeline. Use when converting depth images to point clouds, setting up registered depth, or depth filtering.

### Differential Drive Model in URDF

- Skill folder: [differential-drive-model](../differential-drive-model/SKILL.md)
- Skill key: differential-drive-model
- Search aliases: ROS2 differential drive model, ROS 2 differential drive model, nav2 differential drive model, robotics differential drive model
- Description: Model a differential drive robot in URDF. Use when building base_link, wheel, caster, and drive joint definitions.

### Docker for ROS 2 Development and Deployment

- Skill folder: [docker-ros2](../docker-ros2/SKILL.md)
- Skill key: docker-ros2
- Search aliases: ROS2 docker ros2, ROS 2 docker ros2, nav2 docker ros2, robotics docker ros2
- Description: Use Docker for ROS 2. Use when building Docker images, multi-stage builds, docker-compose for robot subsystems, or GPU/device access.

### DWB Controller — Dynamic Window-Based Local Planner

- Skill folder: [dwb-controller](../dwb-controller/SKILL.md)
- Skill key: dwb-controller
- Search aliases: ROS2 dwb controller, ROS 2 dwb controller, nav2 dwb controller, robotics dwb controller
- Description: Configure Nav2 DWB (Dynamic Window Based) controller. Use when setting velocity samples, forward simulation, or trajectory scoring.

### DWB Critics — Plugin Reference

- Skill folder: [dwb-critics](../dwb-critics/SKILL.md)
- Skill key: dwb-critics
- Search aliases: ROS2 dwb critics, ROS 2 dwb critics, nav2 dwb critics, robotics dwb critics
- Description: Configure DWB critic plugins. Use when tuning GoalDist, PathDist, ObstacleFootprint, GoalAlign, PathAlign, or RotateToGoal critics.

### EKF Sensor Fusion — robot_localization Extended Kalman Filter

- Skill folder: [ekf-sensor-fusion](../ekf-sensor-fusion/SKILL.md)
- Skill key: ekf-sensor-fusion
- Search aliases: ROS2 ekf sensor fusion, ROS 2 ekf sensor fusion, nav2 ekf sensor fusion, robotics ekf sensor fusion
- Description: Configure robot_localization EKF. Use when fusing odometry, IMU, GPS, or visual odometry with the extended Kalman filter.

### Implementing Emergency Stop (E-Stop) Systems

- Skill folder: [emergency-stop](../emergency-stop/SKILL.md)
- Skill key: emergency-stop
- Search aliases: ROS2 emergency stop, ROS 2 emergency stop, nav2 emergency stop, robotics emergency stop
- Description: Implement emergency stop (e-stop) systems. Use when designing NC hardware e-stop, software safety layers, or BT e-stop integration.

### Computing Odometry from Quadrature Encoders

- Skill folder: [encoder-odometry-math](../encoder-odometry-math/SKILL.md)
- Skill key: encoder-odometry-math
- Search aliases: ROS2 encoder odometry math, ROS 2 encoder odometry math, nav2 encoder odometry math, robotics encoder odometry math
- Description: Compute odometry from wheel encoders. Use when implementing quadrature decoding, differential drive kinematics, or pose integration.

### Event Handlers

- Skill folder: [event-handlers](../event-handlers/SKILL.md)
- Skill key: event-handlers
- Search aliases: ROS2 event handlers, ROS 2 event handlers, nav2 event handlers, robotics event handlers
- Description: Use ROS 2 launch event handlers. Use when reacting to process start, exit, or shutdown events in launch files.

### Executors And Callbacks

- Skill folder: [executors-and-callbacks](../executors-and-callbacks/SKILL.md)
- Skill key: executors-and-callbacks
- Search aliases: ROS2 executors and callbacks, ROS 2 executors and callbacks, nav2 executors and callbacks, robotics executors and callbacks
- Description: Configure ROS 2 executors and callback groups. Use when managing single-threaded, multi-threaded, or custom executors.

### CI/CD with GitHub Actions for ROS 2 Packages

- Skill folder: [github-actions-ros2](../github-actions-ros2/SKILL.md)
- Skill key: github-actions-ros2
- Search aliases: ROS2 github actions ros2, ROS 2 github actions ros2, nav2 github actions ros2, robotics github actions ros2
- Description: Set up GitHub Actions CI for ROS 2. Use when configuring ros-tooling/action-ros-ci, matrix builds, linting, or hardware-in-loop testing.

### Global Costmap Configuration

- Skill folder: [global-costmap-config](../global-costmap-config/SKILL.md)
- Skill key: global-costmap-config
- Search aliases: ROS2 global costmap config, ROS 2 global costmap config, nav2 global costmap config, robotics global costmap config
- Description: Configure Nav2 global costmap. Use when setting global costmap size, resolution, update frequency, or static map integration.

### GracefulController and Multiple Controller Plugins

- Skill folder: [graceful-controller](../graceful-controller/SKILL.md)
- Skill key: graceful-controller
- Search aliases: ROS2 graceful controller, ROS 2 graceful controller, nav2 graceful controller, robotics graceful controller
- Description: Configure Nav2 graceful motion controller. Use when needing smooth approach-to-pose behavior with curvature constraints.

### Groot2 Integration for BT Visualization and Editing

- Skill folder: [groot2-integration](../groot2-integration/SKILL.md)
- Skill key: groot2-integration
- Search aliases: ROS2 groot2 integration, ROS 2 groot2 integration, nav2 groot2 integration, robotics groot2 integration
- Description: Use Groot2 for BT visualization and editing. Use when debugging behavior tree execution or building BTs visually.

### Gazebo–ROS 2 Bridge (ros_gz_bridge)

- Skill folder: [gz-ros2-bridge](../gz-ros2-bridge/SKILL.md)
- Skill key: gz-ros2-bridge
- Search aliases: ROS2 gz ros2 bridge, ROS 2 gz ros2 bridge, nav2 gz ros2 bridge, robotics gz ros2 bridge
- Description: Configure ros_gz_bridge. Use when bridging Gazebo and ROS 2 topics, setting up cmd_vel, odom, sensor, or TF bridges.

### Gazebo Harmonic Setup for ROS 2 Jazzy

- Skill folder: [gz-sim-setup](../gz-sim-setup/SKILL.md)
- Skill key: gz-sim-setup
- Search aliases: ROS2 gz sim setup, ROS 2 gz sim setup, nav2 gz sim setup, robotics gz sim setup
- Description: Set up Gazebo Harmonic simulation. Use when installing ros-jazzy-ros-gz, creating SDF worlds, or launching Gazebo with ROS 2.

### Hardware Abstraction Layer in ROS 2

- Skill folder: [hardware-abstraction-layer](../hardware-abstraction-layer/SKILL.md)
- Skill key: hardware-abstraction-layer
- Search aliases: ROS2 hardware abstraction layer, ROS 2 hardware abstraction layer, nav2 hardware abstraction layer, robotics hardware abstraction layer
- Description: Abstract hardware behind ROS 2 interfaces. Use when designing driver nodes, using ros2_control, or swapping hardware transparently.

### Hardware Watchdog Timers for Robot Safety

- Skill folder: [hardware-watchdog](../hardware-watchdog/SKILL.md)
- Skill key: hardware-watchdog
- Search aliases: ROS2 hardware watchdog, ROS 2 hardware watchdog, nav2 hardware watchdog, robotics hardware watchdog
- Description: Implement hardware safety watchdogs. Use when adding serial timeout, MCU WDT, or multi-layer safety stop systems.

### I2C Sensor Integration Patterns

- Skill folder: [i2c-sensor-interface](../i2c-sensor-interface/SKILL.md)
- Skill key: i2c-sensor-interface
- Search aliases: ROS2 i2c sensor interface, ROS 2 i2c sensor interface, nav2 i2c sensor interface, robotics i2c sensor interface
- Description: Interface I2C sensors with microcontrollers. Use when reading VL53L0X, INA219, BMP280 via Wire library or I2C multiplexers.

### image_transport and Compressed Image Topics

- Skill folder: [image-transport-compressed](../image-transport-compressed/SKILL.md)
- Skill key: image-transport-compressed
- Search aliases: ROS2 image transport compressed, ROS 2 image transport compressed, nav2 image transport compressed, robotics image transport compressed
- Description: Use ROS 2 image_transport for compressed images. Use when reducing camera bandwidth, configuring JPEG/PNG/H264 compression.

### IMU Driver Configuration for ROS 2

- Skill folder: [imu-driver-config](../imu-driver-config/SKILL.md)
- Skill key: imu-driver-config
- Search aliases: ROS2 imu driver config, ROS 2 imu driver config, nav2 imu driver config, robotics imu driver config
- Description: Configure IMU drivers for ROS 2. Use when setting up imu_filter_madgwick, complementary filter, or publishing sensor_msgs/Imu.

### IMU Integration for Navigation

- Skill folder: [imu-integration](../imu-integration/SKILL.md)
- Skill key: imu-integration
- Search aliases: ROS2 imu integration, ROS 2 imu integration, nav2 imu integration, robotics imu integration
- Description: Integrate IMU data for localization. Use when configuring IMU input to EKF/UKF, setting covariance, or handling orientation drift.

### Inertia Calculation

- Skill folder: [inertia-calculation](../inertia-calculation/SKILL.md)
- Skill key: inertia-calculation
- Search aliases: ROS2 inertia calculation, ROS 2 inertia calculation, nav2 inertia calculation, robotics inertia calculation
- Description: Calculate inertial properties for URDF. Use when computing mass, center of mass, and inertia tensors for box, cylinder, or sphere links.

### InflationLayer — Deep Tuning Knowledge

- Skill folder: [inflation-layer](../inflation-layer/SKILL.md)
- Skill key: inflation-layer
- Search aliases: ROS2 inflation layer, ROS 2 inflation layer, nav2 inflation layer, robotics inflation layer
- Description: Tune Nav2 inflation layer. Use when adjusting cost_scaling_factor, inflation_radius, or understanding the exponential decay cost formula.

### Intra Process Comms

- Skill folder: [intra-process-comms](../intra-process-comms/SKILL.md)
- Skill key: intra-process-comms
- Search aliases: ROS2 intra process comms, ROS 2 intra process comms, nav2 intra process comms, robotics intra process comms
- Description: Enable ROS 2 intra-process communication. Use when optimizing zero-copy message passing between nodes in the same process.

### Joint Types and Limits

- Skill folder: [joint-types-and-limits](../joint-types-and-limits/SKILL.md)
- Skill key: joint-types-and-limits
- Search aliases: ROS2 joint types and limits, ROS 2 joint types and limits, nav2 joint types and limits, robotics joint types and limits
- Description: Configure URDF joint types and limits. Use when setting up fixed, continuous, revolute, or prismatic joints with effort/velocity limits.

### Keepout Zones

- Skill folder: [keepout-zones](../keepout-zones/SKILL.md)
- Skill key: keepout-zones
- Search aliases: ROS2 keepout zones, ROS 2 keepout zones, nav2 keepout zones, robotics keepout zones
- Description: Set up Nav2 keepout zones. Use when defining no-go areas, creating filter mask maps, or excluding regions from navigation.

### LaserScan Processing

- Skill folder: [laser-scan-processing](../laser-scan-processing/SKILL.md)
- Skill key: laser-scan-processing
- Search aliases: ROS2 laser scan processing, ROS 2 laser scan processing, nav2 laser scan processing, robotics laser scan processing
- Description: Process LaserScan data in ROS 2. Use when filtering, segmenting, or extracting features from 2D lidar scans.

### Launch Files

- Skill folder: [launch-files](../launch-files/SKILL.md)
- Skill key: launch-files
- Search aliases: ROS2 launch files, ROS 2 launch files, nav2 launch files, robotics launch files
- Description: Write ROS 2 Python launch files. Use when creating launch descriptions, composing nodes, passing parameters, or including other launch files.

### LIDAR Driver Configuration for ROS 2

- Skill folder: [lidar-driver-config](../lidar-driver-config/SKILL.md)
- Skill key: lidar-driver-config
- Search aliases: ROS2 lidar driver config, ROS 2 lidar driver config, nav2 lidar driver config, robotics lidar driver config
- Description: Configure lidar drivers for ROS 2. Use when setting up LD19, RPLidar, Hokuyo, or Velodyne driver parameters.

### LIDAR Filtering with laser_filters

- Skill folder: [lidar-filtering](../lidar-filtering/SKILL.md)
- Skill key: lidar-filtering
- Search aliases: ROS2 lidar filtering, ROS 2 lidar filtering, nav2 lidar filtering, robotics lidar filtering
- Description: Filter lidar data with laser_filters. Use when removing angular ranges, applying median filters, or shadow/speckle filtering.

### Lidar Odometry — Scan Matching for Motion Estimation

- Skill folder: [lidar-odometry](../lidar-odometry/SKILL.md)
- Skill key: lidar-odometry
- Search aliases: ROS2 lidar odometry, ROS 2 lidar odometry, nav2 lidar odometry, robotics lidar odometry
- Description: Set up lidar odometry. Use when using laser-based ego-motion with rf2o_laser_odometry or KISS-ICP.

### Lifecycle Nodes

- Skill folder: [lifecycle-nodes](../lifecycle-nodes/SKILL.md)
- Skill key: lifecycle-nodes
- Search aliases: ROS2 lifecycle nodes, ROS 2 lifecycle nodes, nav2 lifecycle nodes, robotics lifecycle nodes
- Description: Implement ROS 2 managed lifecycle nodes. Use when adding on_configure, on_activate, on_deactivate, on_cleanup transitions.

### Local Costmap Configuration

- Skill folder: [local-costmap-config](../local-costmap-config/SKILL.md)
- Skill key: local-costmap-config
- Search aliases: ROS2 local costmap config, ROS 2 local costmap config, nav2 local costmap config, robotics local costmap config
- Description: Configure Nav2 local costmap. Use when setting rolling window size, resolution, update frequency, or sensor sources for local planning.

### Localization Recovery — Detecting and Fixing Localization Failures

- Skill folder: [localization-recovery](../localization-recovery/SKILL.md)
- Skill key: localization-recovery
- Search aliases: ROS2 localization recovery, ROS 2 localization recovery, nav2 localization recovery, robotics localization recovery
- Description: Handle localization failures and recovery. Use when AMCL diverges, global relocalization is needed, or handling kidnapped robot.

### Logging And Diagnostics

- Skill folder: [logging-and-diagnostics](../logging-and-diagnostics/SKILL.md)
- Skill key: logging-and-diagnostics
- Search aliases: ROS2 logging and diagnostics, ROS 2 logging and diagnostics, nav2 logging and diagnostics, robotics logging and diagnostics
- Description: Configure ROS 2 logging and diagnostics. Use when setting log levels, aggregating diagnostics, or publishing system health.

### Loop Closure in SLAM

- Skill folder: [loop-closure](../loop-closure/SKILL.md)
- Skill key: loop-closure
- Search aliases: ROS2 loop closure, ROS 2 loop closure, nav2 loop closure, robotics loop closure
- Description: Understand and tune loop closure. Use when debugging SLAM drift, configuring loop closure detection, or handling false loop closures.

### Map File Formats in ROS 2

- Skill folder: [map-formats](../map-formats/SKILL.md)
- Skill key: map-formats
- Search aliases: ROS2 map formats, ROS 2 map formats, nav2 map formats, robotics map formats
- Description: Understand ROS 2 map formats. Use when working with PGM/PNG occupancy grids, YAML metadata, or map resolution/origin.

### Map Merging Techniques

- Skill folder: [map-merging](../map-merging/SKILL.md)
- Skill key: map-merging
- Search aliases: ROS2 map merging, ROS 2 map merging, nav2 map merging, robotics map merging
- Description: Merge multiple maps. Use when combining maps from different sessions, robots, or partial mapping runs.

### Nav2 Map Saver Configuration

- Skill folder: [map-saver-config](../map-saver-config/SKILL.md)
- Skill key: map-saver-config
- Search aliases: ROS2 map saver config, ROS 2 map saver config, nav2 map saver config, robotics map saver config
- Description: Configure Nav2 map saver. Use when saving maps from SLAM, setting thresholds, or automatic periodic map saving.

### Nav2 Map Server Configuration

- Skill folder: [map-server-config](../map-server-config/SKILL.md)
- Skill key: map-server-config
- Search aliases: ROS2 map server config, ROS 2 map server config, nav2 map server config, robotics map server config
- Description: Configure Nav2 map server. Use when loading OccupancyGrid maps, setting YAML parameters, or serving maps to the navigation stack.

### Indoor Mapping Best Practices

- Skill folder: [mapping-best-practices](../mapping-best-practices/SKILL.md)
- Skill key: mapping-best-practices
- Search aliases: ROS2 mapping best practices, ROS 2 mapping best practices, nav2 mapping best practices, robotics mapping best practices
- Description: Follow SLAM mapping best practices. Use when planning a mapping run, choosing SLAM parameters, or improving map quality.

### Message Filters

- Skill folder: [message-filters](../message-filters/SKILL.md)
- Skill key: message-filters
- Search aliases: ROS2 message filters, ROS 2 message filters, nav2 message filters, robotics message filters
- Description: Use ROS 2 message_filters for time synchronization. Use when synchronizing multiple topic callbacks with ApproximateTimeSynchronizer.

### micro-ROS on Microcontrollers for ROS 2 Integration

- Skill folder: [micro-ros-setup](../micro-ros-setup/SKILL.md)
- Skill key: micro-ros-setup
- Search aliases: ROS2 micro ros setup, ROS 2 micro ros setup, nav2 micro ros setup, robotics micro ros setup
- Description: Set up micro-ROS on microcontrollers. Use when running ROS 2 publishers/subscribers directly on Teensy, ESP32, or STM32.

### Interfacing with Motor Controllers in ROS 2

- Skill folder: [motor-controller-interface](../motor-controller-interface/SKILL.md)
- Skill key: motor-controller-interface
- Search aliases: ROS2 motor controller interface, ROS 2 motor controller interface, nav2 motor controller interface, robotics motor controller interface
- Description: Interface with motor controllers (RoboClaw, ODrive). Use when configuring packet serial, velocity PID, or encoder feedback.

### MPPI Controller — Model Predictive Path Integral Control

- Skill folder: [mppi-controller](../mppi-controller/SKILL.md)
- Skill key: mppi-controller
- Search aliases: ROS2 mppi controller, ROS 2 mppi controller, nav2 mppi controller, robotics mppi controller
- Description: Tune MPPI controller for Nav2. Use when configuring model_predictive_path_integral, trajectory rollouts, batch_size, time_steps, or velocity limits.

### MPPI Critics — Exhaustive Reference

- Skill folder: [mppi-critics](../mppi-critics/SKILL.md)
- Skill key: mppi-critics
- Search aliases: ROS2 mppi critics, ROS 2 mppi critics, nav2 mppi critics, robotics mppi critics
- Description: Configure MPPI critic plugins. Use when tuning ConstraintCritic, CostCritic, GoalCritic, GoalAngleCritic, PathAlignCritic, PathFollowCritic, PathAngleCritic, PreferForwardCritic, or VelocityDeadbandCritic weights and parameters.

### MPPI Trajectory Visualization

- Skill folder: [mppi-trajectory-visualization](../mppi-trajectory-visualization/SKILL.md)
- Skill key: mppi-trajectory-visualization
- Search aliases: ROS2 mppi trajectory visualization, ROS 2 mppi trajectory visualization, nav2 mppi trajectory visualization, robotics mppi trajectory visualization
- Description: Visualize MPPI trajectory rollouts. Use when debugging MPPI controller behavior, viewing sampled trajectories, or analyzing critic scoring.

### Multi-Floor Navigation

- Skill folder: [multi-floor-mapping](../multi-floor-mapping/SKILL.md)
- Skill key: multi-floor-mapping
- Search aliases: ROS2 multi floor mapping, ROS 2 multi floor mapping, nav2 multi floor mapping, robotics multi floor mapping
- Description: Handle multi-floor mapping. Use when managing separate maps per floor, floor transitions, or multi-level navigation.

### Multi-Goal Navigation Behavior Trees

- Skill folder: [multi-goal-navigation-bt](../multi-goal-navigation-bt/SKILL.md)
- Skill key: multi-goal-navigation-bt
- Search aliases: ROS2 multi goal navigation bt, ROS 2 multi goal navigation bt, nav2 multi goal navigation bt, robotics multi goal navigation bt
- Description: Build multi-goal navigation behavior trees. Use when sequencing multiple NavigateToPose goals or waypoint following in a BT.

### Multi-Sensor Fusion — Advanced Patterns

- Skill folder: [multi-sensor-fusion](../multi-sensor-fusion/SKILL.md)
- Skill key: multi-sensor-fusion
- Search aliases: ROS2 multi sensor fusion, ROS 2 multi sensor fusion, nav2 multi sensor fusion, robotics multi sensor fusion
- Description: Fuse multiple sensor sources for localization. Use when combining wheel odom + IMU + lidar + visual odometry in a single EKF/UKF.

### Nav2 Architecture Overview

- Skill folder: [nav2-architecture-overview](../nav2-architecture-overview/SKILL.md)
- Skill key: nav2-architecture-overview
- Search aliases: ROS2 nav2 architecture overview, ROS 2 nav2 architecture overview, nav2 nav2 architecture overview, robotics nav2 architecture overview
- Description: Understand Nav2 architecture and component interactions. Use when learning how planner, controller, BT navigator, and costmaps fit together.

### Nav2 Error Codes

- Skill folder: [nav2-error-codes](../nav2-error-codes/SKILL.md)
- Skill key: nav2-error-codes
- Search aliases: ROS2 nav2 error codes, ROS 2 nav2 error codes, nav2 nav2 error codes, robotics nav2 error codes
- Description: Interpret Nav2 error and result codes. Use when debugging navigation failures, handling planner/controller errors, or recovery logic.

### Nav2 Lifecycle Management

- Skill folder: [nav2-lifecycle-management](../nav2-lifecycle-management/SKILL.md)
- Skill key: nav2-lifecycle-management
- Search aliases: ROS2 nav2 lifecycle management, ROS 2 nav2 lifecycle management, nav2 nav2 lifecycle management, robotics nav2 lifecycle management
- Description: Manage Nav2 lifecycle node transitions. Use when debugging startup, configuring lifecycle_manager, or handling node state transitions.

### Nav2 YAML Parameter Structure

- Skill folder: [nav2-params-structure](../nav2-params-structure/SKILL.md)
- Skill key: nav2-params-structure
- Search aliases: ROS2 nav2 params structure, ROS 2 nav2 params structure, nav2 nav2 params structure, robotics nav2 params structure
- Description: Structure Nav2 YAML parameter files. Use when organizing navigation.yaml, understanding double-namespace pattern, or setting ROS parameters.

### Nav2 RViz2 Tools and Visualization

- Skill folder: [nav2-rviz-tools](../nav2-rviz-tools/SKILL.md)
- Skill key: nav2-rviz-tools
- Search aliases: ROS2 nav2 rviz tools, ROS 2 nav2 rviz tools, nav2 nav2 rviz tools, robotics nav2 rviz tools
- Description: Use Nav2 RViz tools and panels. Use when setting initial pose, sending goals, or visualizing costmaps and paths in RViz2.

### Nav2 Simple Commander (Python API)

- Skill folder: [nav2-simple-commander](../nav2-simple-commander/SKILL.md)
- Skill key: nav2-simple-commander
- Search aliases: ROS2 nav2 simple commander, ROS 2 nav2 simple commander, nav2 nav2 simple commander, robotics nav2 simple commander
- Description: Use Nav2 SimpleCommander Python API. Use when sending navigation goals programmatically, checking nav state, or canceling goals.

### NavFn Planner

- Skill folder: [navfn-planner](../navfn-planner/SKILL.md)
- Skill key: navfn-planner
- Search aliases: ROS2 navfn planner, ROS 2 navfn planner, nav2 navfn planner, robotics navfn planner
- Description: Configure Nav2 NavFn planner. Use when using Dijkstra or A* global planning, setting tolerance, or allowing_unknown.

### Object Detection Pipeline

- Skill folder: [object-detection-pipeline](../object-detection-pipeline/SKILL.md)
- Skill key: object-detection-pipeline
- Search aliases: ROS2 object detection pipeline, ROS 2 object detection pipeline, nav2 object detection pipeline, robotics object detection pipeline
- Description: Build an object detection pipeline in ROS 2. Use when processing camera images, running neural network inference, and publishing detections.

### ObstacleLayer (2D)

- Skill folder: [obstacle-layer](../obstacle-layer/SKILL.md)
- Skill key: obstacle-layer
- Search aliases: ROS2 obstacle layer, ROS 2 obstacle layer, nav2 obstacle layer, robotics obstacle layer
- Description: Configure Nav2 obstacle layer. Use when adding laser or pointcloud obstacles, setting raytrace/obstacle ranges, or clearing parameters.

### Package Configuration: package.xml and CMakeLists.txt

- Skill folder: [package-xml-cmake](../package-xml-cmake/SKILL.md)
- Skill key: package-xml-cmake
- Search aliases: ROS2 package xml cmake, ROS 2 package xml cmake, nav2 package xml cmake, robotics package xml cmake
- Description: Configure ROS 2 package.xml and CMakeLists.txt. Use when creating ament_cmake or ament_python packages, declaring dependencies.

### Parameter Handling

- Skill folder: [parameter-handling](../parameter-handling/SKILL.md)
- Skill key: parameter-handling
- Search aliases: ROS2 parameter handling, ROS 2 parameter handling, nav2 parameter handling, robotics parameter handling
- Description: Declare and use ROS 2 parameters. Use when adding declare_parameter, parameter callbacks, or dynamic reconfigure.

### Path Tracking Metrics — Measuring Navigation Quality

- Skill folder: [path-tracking-metrics](../path-tracking-metrics/SKILL.md)
- Skill key: path-tracking-metrics
- Search aliases: ROS2 path tracking metrics, ROS 2 path tracking metrics, nav2 path tracking metrics, robotics path tracking metrics
- Description: Measure path tracking performance. Use when computing cross-track error, heading error, or evaluating controller quality.

### Patrol Behavior Tree Design

- Skill folder: [patrol-behavior-tree](../patrol-behavior-tree/SKILL.md)
- Skill key: patrol-behavior-tree
- Search aliases: ROS2 patrol behavior tree, ROS 2 patrol behavior tree, nav2 patrol behavior tree, robotics patrol behavior tree
- Description: Build a patrol behavior tree. Use when creating a BT for cyclic waypoint patrol with recovery and battery monitoring.

### Profiling ROS 2 System Performance

- Skill folder: [performance-profiling](../performance-profiling/SKILL.md)
- Skill key: performance-profiling
- Search aliases: ROS2 performance profiling, ROS 2 performance profiling, nav2 performance profiling, robotics performance profiling
- Description: Profile ROS 2 system performance. Use when measuring topic rates, callback timing, CPU usage, or end-to-end latency.

### Person Tracking

- Skill folder: [person-tracking](../person-tracking/SKILL.md)
- Skill key: person-tracking
- Search aliases: ROS2 person tracking, ROS 2 person tracking, nav2 person tracking, robotics person tracking
- Description: Track people in ROS 2. Use when following detected persons, maintaining track IDs, or estimating person positions in 3D.

### Physics Engine Tuning for Stable Simulation

- Skill folder: [physics-tuning](../physics-tuning/SKILL.md)
- Skill key: physics-tuning
- Search aliases: ROS2 physics tuning, ROS 2 physics tuning, nav2 physics tuning, robotics physics tuning
- Description: Tune Gazebo physics simulation. Use when adjusting step size, solver iterations, contact parameters, or debugging simulation instability.

### Planner Benchmarking

- Skill folder: [planner-benchmarking](../planner-benchmarking/SKILL.md)
- Skill key: planner-benchmarking
- Search aliases: ROS2 planner benchmarking, ROS 2 planner benchmarking, nav2 planner benchmarking, robotics planner benchmarking
- Description: Benchmark Nav2 planner performance. Use when measuring planning time, path length, or comparing planner quality.

### Planner Comparison and Selection Guide

- Skill folder: [planner-comparison](../planner-comparison/SKILL.md)
- Skill key: planner-comparison
- Search aliases: ROS2 planner comparison, ROS 2 planner comparison, nav2 planner comparison, robotics planner comparison
- Description: Compare Nav2 planners (NavFn, SMAC 2D, Hybrid-A*, Lattice, Theta*). Use when choosing a planner for your robot type and environment.

### PointCloud2 Processing

- Skill folder: [pointcloud-processing](../pointcloud-processing/SKILL.md)
- Skill key: pointcloud-processing
- Search aliases: ROS2 pointcloud processing, ROS 2 pointcloud processing, nav2 pointcloud processing, robotics pointcloud processing
- Description: Process PointCloud2 data in ROS 2. Use when filtering, downsampling, or segmenting 3D point clouds with PCL.

### Robot Power Management and Distribution

- Skill folder: [power-management](../power-management/SKILL.md)
- Skill key: power-management
- Search aliases: ROS2 power management, ROS 2 power management, nav2 power management, robotics power management
- Description: Design robot power distribution. Use when sizing batteries, planning voltage rails, monitoring power rails, or charging systems.

### Python Node Boilerplate

- Skill folder: [python-node-boilerplate](../python-node-boilerplate/SKILL.md)
- Skill key: python-node-boilerplate
- Search aliases: ROS2 python node boilerplate, ROS 2 python node boilerplate, nav2 python node boilerplate, robotics python node boilerplate
- Description: Create ROS 2 Python rclpy nodes. Use when writing a new Python node, subscriber, publisher, or timer callback.

### Qos Profiles

- Skill folder: [qos-profiles](../qos-profiles/SKILL.md)
- Skill key: qos-profiles
- Search aliases: ROS2 qos profiles, ROS 2 qos profiles, nav2 qos profiles, robotics qos profiles
- Description: Configure ROS 2 Quality of Service profiles. Use when setting reliability, durability, history depth, or deadline policies.

### RangeSensorLayer

- Skill folder: [range-sensor-layer](../range-sensor-layer/SKILL.md)
- Skill key: range-sensor-layer
- Search aliases: ROS2 range sensor layer, ROS 2 range sensor layer, nav2 range sensor layer, robotics range sensor layer
- Description: Configure Nav2 range sensor layer. Use when integrating ultrasonic, IR, or VL53L0X time-of-flight range sensors into the costmap.

### Recovery Behavior Tree Design

- Skill folder: [recovery-behavior-tree](../recovery-behavior-tree/SKILL.md)
- Skill key: recovery-behavior-tree
- Search aliases: ROS2 recovery behavior tree, ROS 2 recovery behavior tree, nav2 recovery behavior tree, robotics recovery behavior tree
- Description: Build recovery behavior trees. Use when designing fallback recovery sequences for stuck detection and resolution.

### Regulated Pure Pursuit Controller (RPP)

- Skill folder: [regulated-pure-pursuit](../regulated-pure-pursuit/SKILL.md)
- Skill key: regulated-pure-pursuit
- Search aliases: ROS2 regulated pure pursuit, ROS 2 regulated pure pursuit, nav2 regulated pure pursuit, robotics regulated pure pursuit
- Description: Configure Nav2 Regulated Pure Pursuit controller. Use when setting lookahead distance, curvature regulation, or approach velocity scaling.

### robot_state_publisher and joint_state_publisher

- Skill folder: [robot-state-publisher](../robot-state-publisher/SKILL.md)
- Skill key: robot-state-publisher
- Search aliases: ROS2 robot state publisher, ROS 2 robot state publisher, nav2 robot state publisher, robotics robot state publisher
- Description: Configure robot_state_publisher. Use when publishing TF from URDF, launching with xacro, or using joint_state_publisher for testing.

### Ros2 Testing

- Skill folder: [ros2-testing](../ros2-testing/SKILL.md)
- Skill key: ros2-testing
- Search aliases: ROS2 ros2 testing, ROS 2 ros2 testing, nav2 ros2 testing, robotics ros2 testing
- Description: Write tests for ROS 2 nodes. Use when creating unit tests with pytest, gtest, or launch_testing integration tests.

### Analyzing rosbag2 Data Offline

- Skill folder: [rosbag2-analysis](../rosbag2-analysis/SKILL.md)
- Skill key: rosbag2-analysis
- Search aliases: ROS2 rosbag2 analysis, ROS 2 rosbag2 analysis, nav2 rosbag2 analysis, robotics rosbag2 analysis
- Description: Analyze rosbag2 data offline. Use when reading bag files in Python, plotting trajectories, timing analysis, or mcap format.

### Rosbag2 Recording

- Skill folder: [rosbag2-recording](../rosbag2-recording/SKILL.md)
- Skill key: rosbag2-recording
- Search aliases: ROS2 rosbag2 recording, ROS 2 rosbag2 recording, nav2 rosbag2 recording, robotics rosbag2 recording
- Description: Record and play back ROS 2 bag files. Use when configuring rosbag2 recording, storage backends, or playback options.

### Managing Dependencies with rosdep

- Skill folder: [rosdep-dependencies](../rosdep-dependencies/SKILL.md)
- Skill key: rosdep-dependencies
- Search aliases: ROS2 rosdep dependencies, ROS 2 rosdep dependencies, nav2 rosdep dependencies, robotics rosdep dependencies
- Description: Manage ROS 2 dependencies with rosdep. Use when installing package dependencies, creating custom rosdep keys, or resolving missing packages.

### RotationShimController

- Skill folder: [rotation-shim-controller](../rotation-shim-controller/SKILL.md)
- Skill key: rotation-shim-controller
- Search aliases: ROS2 rotation shim controller, ROS 2 rotation shim controller, nav2 rotation shim controller, robotics rotation shim controller
- Description: Configure Nav2 rotation shim controller. Use when the robot needs to rotate in place before following a path, setting angular_dist_threshold.

### RViz2 Configuration for Robot Visualization

- Skill folder: [rviz2-config](../rviz2-config/SKILL.md)
- Skill key: rviz2-config
- Search aliases: ROS2 rviz2 config, ROS 2 rviz2 config, nav2 rviz2 config, robotics rviz2 config
- Description: Configure RViz2 visualization. Use when setting up displays, camera views, QoS overrides, or saving .rviz config files.

### Sensor Frame Mounting in URDF

- Skill folder: [sensor-frame-mounting](../sensor-frame-mounting/SKILL.md)
- Skill key: sensor-frame-mounting
- Search aliases: ROS2 sensor frame mounting, ROS 2 sensor frame mounting, nav2 sensor frame mounting, robotics sensor frame mounting
- Description: Mount sensor frames in URDF. Use when adding camera, lidar, IMU, or GPS frame links and transforms to the robot description.

### Designing Robust Serial Protocols Between ROS 2 and Microcontrollers

- Skill folder: [serial-communication-protocol](../serial-communication-protocol/SKILL.md)
- Skill key: serial-communication-protocol
- Search aliases: ROS2 serial communication protocol, ROS 2 serial communication protocol, nav2 serial communication protocol, robotics serial communication protocol
- Description: Design serial communication protocols. Use when building packet-based UART communication between ROS 2 and microcontrollers.

### Service Patterns

- Skill folder: [service-patterns](../service-patterns/SKILL.md)
- Skill key: service-patterns
- Search aliases: ROS2 service patterns, ROS 2 service patterns, nav2 service patterns, robotics service patterns
- Description: Implement ROS 2 service servers and clients. Use when creating request/response communication patterns.

### PWM Servo Control from Microcontrollers

- Skill folder: [servo-control](../servo-control/SKILL.md)
- Skill key: servo-control
- Search aliases: ROS2 servo control, ROS 2 servo control, nav2 servo control, robotics servo control
- Description: Control PWM servos from microcontrollers. Use when driving standard/continuous servos, implementing easing, or gripper control.

### Simulation Time Management in ROS 2

- Skill folder: [sim-time-management](../sim-time-management/SKILL.md)
- Skill key: sim-time-management
- Search aliases: ROS2 sim time management, ROS 2 sim time management, nav2 sim time management, robotics sim time management
- Description: Manage simulation time in ROS 2. Use when setting use_sim_time, debugging clock desync, or configuring /clock topic bridging.

### Simulated Sensors in Gazebo Harmonic

- Skill folder: [simulated-sensors](../simulated-sensors/SKILL.md)
- Skill key: simulated-sensors
- Search aliases: ROS2 simulated sensors, ROS 2 simulated sensors, nav2 simulated sensors, robotics simulated sensors
- Description: Simulate sensors in Gazebo. Use when configuring simulated IMU, lidar, camera, depth camera, GPS, or contact sensor noise models.

### Simulation-Based Automated Testing

- Skill folder: [simulation-testing](../simulation-testing/SKILL.md)
- Skill key: simulation-testing
- Search aliases: ROS2 simulation testing, ROS 2 simulation testing, nav2 simulation testing, robotics simulation testing
- Description: Write simulation-based integration tests. Use when using launch_testing with Gazebo, headless CI testing, or automated navigation tests.

### SLAM Toolbox Lifelong Mode

- Skill folder: [slam-toolbox-lifelong](../slam-toolbox-lifelong/SKILL.md)
- Skill key: slam-toolbox-lifelong
- Search aliases: ROS2 slam toolbox lifelong, ROS 2 slam toolbox lifelong, nav2 slam toolbox lifelong, robotics slam toolbox lifelong
- Description: Configure SLAM Toolbox lifelong mode. Use when updating maps over time, setting map update/trim parameters, or persistent mapping.

### SLAM Toolbox Online Synchronous Mode

- Skill folder: [slam-toolbox-online](../slam-toolbox-online/SKILL.md)
- Skill key: slam-toolbox-online
- Search aliases: ROS2 slam toolbox online, ROS 2 slam toolbox online, nav2 slam toolbox online, robotics slam toolbox online
- Description: Configure SLAM Toolbox online mode. Use when running real-time SLAM, setting scan matching, loop closure, or solver parameters.

### SMAC Lattice Planner

- Skill folder: [smac-lattice-planner](../smac-lattice-planner/SKILL.md)
- Skill key: smac-lattice-planner
- Search aliases: ROS2 smac lattice planner, ROS 2 smac lattice planner, nav2 smac lattice planner, robotics smac lattice planner
- Description: Configure Nav2 SMAC Lattice planner. Use when using pre-computed motion primitives for non-circular or complex robot footprints.

### SMAC Planner 2D

- Skill folder: [smac-planner-2d](../smac-planner-2d/SKILL.md)
- Skill key: smac-planner-2d
- Search aliases: ROS2 smac planner 2d, ROS 2 smac planner 2d, nav2 smac planner 2d, robotics smac planner 2d
- Description: Configure Nav2 SMAC 2D planner. Use when using 8-connected grid search, setting maximum_iterations, or cost penalties.

### SMAC Hybrid-A* Planner

- Skill folder: [smac-planner-hybrid-a-star](../smac-planner-hybrid-a-star/SKILL.md)
- Skill key: smac-planner-hybrid-a-star
- Search aliases: ROS2 smac planner hybrid a star, ROS 2 smac planner hybrid a star, nav2 smac planner hybrid a star, robotics smac planner hybrid a star
- Description: Configure Nav2 SMAC Hybrid-A* planner. Use when planning kinematically feasible paths with minimum turning radius constraints.

### Spatial AI with DepthAI and OAK-D

- Skill folder: [spatial-ai-depthai](../spatial-ai-depthai/SKILL.md)
- Skill key: spatial-ai-depthai
- Search aliases: ROS2 spatial ai depthai, ROS 2 spatial ai depthai, nav2 spatial ai depthai, robotics spatial ai depthai
- Description: Use DepthAI/OAK-D spatial AI cameras. Use when running on-device neural inference, stereo depth, or spatial object detection.

### Speed-Restricted Zones

- Skill folder: [speed-restricted-zones](../speed-restricted-zones/SKILL.md)
- Skill key: speed-restricted-zones
- Search aliases: ROS2 speed restricted zones, ROS 2 speed restricted zones, nav2 speed restricted zones, robotics speed restricted zones
- Description: Configure Nav2 speed restricted zones. Use when limiting robot velocity in specific map areas via costmap filter masks.

### Spin Recovery Behavior

- Skill folder: [spin-behavior](../spin-behavior/SKILL.md)
- Skill key: spin-behavior
- Search aliases: ROS2 spin behavior, ROS 2 spin behavior, nav2 spin behavior, robotics spin behavior
- Description: Configure Nav2 spin recovery behavior. Use when tuning spin_dist, max_rotational_vel, or in-place rotation for stuck recovery.

### StaticLayer Plugin

- Skill folder: [static-layer](../static-layer/SKILL.md)
- Skill key: static-layer
- Search aliases: ROS2 static layer, ROS 2 static layer, nav2 static layer, robotics static layer
- Description: Configure Nav2 static layer. Use when loading a map into the costmap, setting map_topic, or handling map updates.

### Auto-Starting ROS 2 Nodes on Boot with systemd

- Skill folder: [systemd-autostart](../systemd-autostart/SKILL.md)
- Skill key: systemd-autostart
- Search aliases: ROS2 systemd autostart, ROS 2 systemd autostart, nav2 systemd autostart, robotics systemd autostart
- Description: Auto-start ROS 2 with systemd. Use when creating service files for robot boot, managing dependencies, or viewing logs.

### Teensy 4.1 with PlatformIO for ROS 2 Hardware Integration

- Skill folder: [teensy-platformio](../teensy-platformio/SKILL.md)
- Skill key: teensy-platformio
- Search aliases: ROS2 teensy platformio, ROS 2 teensy platformio, nav2 teensy platformio, robotics teensy platformio
- Description: Set up Teensy 4.1 with PlatformIO. Use when configuring platformio.ini, IntervalTimer, DMA ADC, or TeensyThreads.

### Tf2 Transforms

- Skill folder: [tf2-transforms](../tf2-transforms/SKILL.md)
- Skill key: tf2-transforms
- Search aliases: ROS2 tf2 transforms, ROS 2 tf2 transforms, nav2 tf2 transforms, robotics tf2 transforms
- Description: Work with ROS 2 TF2 transforms. Use when broadcasting, listening, or looking up transforms between coordinate frames.

### Theta* Planner

- Skill folder: [theta-star-planner](../theta-star-planner/SKILL.md)
- Skill key: theta-star-planner
- Search aliases: ROS2 theta star planner, ROS 2 theta star planner, nav2 theta star planner, robotics theta star planner
- Description: Configure Nav2 Theta* planner. Use when generating any-angle smooth paths with line-of-sight optimization.

### Time Duration Rate

- Skill folder: [time-duration-rate](../time-duration-rate/SKILL.md)
- Skill key: time-duration-rate
- Search aliases: ROS2 time duration rate, ROS 2 time duration rate, nav2 time duration rate, robotics time duration rate
- Description: Work with ROS 2 time, duration, and rate. Use when handling simulation time, timers, or time-based logic.

### Topic Pub Sub

- Skill folder: [topic-pub-sub](../topic-pub-sub/SKILL.md)
- Skill key: topic-pub-sub
- Search aliases: ROS2 topic pub sub, ROS 2 topic pub sub, nav2 topic pub sub, robotics topic pub sub
- Description: Implement ROS 2 topic publishers and subscribers. Use when setting up pub/sub communication with proper QoS.

### Writing udev Rules for Persistent USB Device Naming

- Skill folder: [udev-rules](../udev-rules/SKILL.md)
- Skill key: udev-rules
- Search aliases: ROS2 udev rules, ROS 2 udev rules, nav2 udev rules, robotics udev rules
- Description: Write udev rules for persistent USB naming. Use when creating /dev/ symlinks for lidar, motor controller, or Teensy serial ports.

### UKF Sensor Fusion — robot_localization Unscented Kalman Filter

- Skill folder: [ukf-sensor-fusion](../ukf-sensor-fusion/SKILL.md)
- Skill key: ukf-sensor-fusion
- Search aliases: ROS2 ukf sensor fusion, ROS 2 ukf sensor fusion, nav2 ukf sensor fusion, robotics ukf sensor fusion
- Description: Configure robot_localization UKF. Use when using unscented Kalman filter for non-linear sensor fusion.

### URDF Fundamentals

- Skill folder: [urdf-fundamentals](../urdf-fundamentals/SKILL.md)
- Skill key: urdf-fundamentals
- Search aliases: ROS2 urdf fundamentals, ROS 2 urdf fundamentals, nav2 urdf fundamentals, robotics urdf fundamentals
- Description: Write URDF robot descriptions. Use when creating links, joints, visual/collision/inertial elements, or understanding the URDF tree structure.

### Adding Gazebo Plugins to URDF/Xacro

- Skill folder: [urdf-gz-plugins](../urdf-gz-plugins/SKILL.md)
- Skill key: urdf-gz-plugins
- Search aliases: ROS2 urdf gz plugins, ROS 2 urdf gz plugins, nav2 urdf gz plugins, robotics urdf gz plugins
- Description: Add Gazebo plugins to URDF/Xacro. Use when configuring gz-sim-diff-drive, joint-state-publisher, IMU, lidar, or camera simulation plugins.

### Velocity Smoother

- Skill folder: [velocity-smoother](../velocity-smoother/SKILL.md)
- Skill key: velocity-smoother
- Search aliases: ROS2 velocity smoother, ROS 2 velocity smoother, nav2 velocity smoother, robotics velocity smoother
- Description: Configure Nav2 velocity smoother. Use when smoothing cmd_vel output, setting acceleration limits, or reducing jerky motion.

### Visual Odometry for Robot Localization

- Skill folder: [visual-odometry](../visual-odometry/SKILL.md)
- Skill key: visual-odometry
- Search aliases: ROS2 visual odometry, ROS 2 visual odometry, nav2 visual odometry, robotics visual odometry
- Description: Set up visual odometry for ROS 2. Use when using camera-based ego-motion estimation with RTAB-Map, ORB-SLAM, or libviso2.

### VoxelLayer (3D)

- Skill folder: [voxel-layer](../voxel-layer/SKILL.md)
- Skill key: voxel-layer
- Search aliases: ROS2 voxel layer, ROS 2 voxel layer, nav2 voxel layer, robotics voxel layer
- Description: Configure Nav2 voxel layer for 3D obstacle detection. Use when using depth cameras or 3D lidar, setting z_voxels, mark/clear heights.

### Wait Recovery Behavior

- Skill folder: [wait-behavior](../wait-behavior/SKILL.md)
- Skill key: wait-behavior
- Search aliases: ROS2 wait behavior, ROS 2 wait behavior, nav2 wait behavior, robotics wait behavior
- Description: Configure Nav2 wait recovery behavior. Use when adding timed waits for dynamic obstacle clearing or sensor stabilization.

### Wall Line Extraction

- Skill folder: [wall-line-extraction](../wall-line-extraction/SKILL.md)
- Skill key: wall-line-extraction
- Search aliases: ROS2 wall line extraction, ROS 2 wall line extraction, nav2 wall line extraction, robotics wall line extraction
- Description: Extract wall lines from lidar data. Use when detecting walls, fitting lines to scan segments, or building geometric maps.

### Waypoint Follower

- Skill folder: [waypoint-follower](../waypoint-follower/SKILL.md)
- Skill key: waypoint-follower
- Search aliases: ROS2 waypoint follower, ROS 2 waypoint follower, nav2 waypoint follower, robotics waypoint follower
- Description: Use Nav2 waypoint follower. Use when sending multiple sequential goals, adding task executors at waypoints, or patrol routes.

### Wheel Odometry for Differential Drive

- Skill folder: [wheel-odometry-model](../wheel-odometry-model/SKILL.md)
- Skill key: wheel-odometry-model
- Search aliases: ROS2 wheel odometry model, ROS 2 wheel odometry model, nav2 wheel odometry model, robotics wheel odometry model
- Description: Configure wheel odometry model. Use when computing differential drive odometry, calibrating wheel parameters, or setting covariance.

### ROS 2 Workspace Overlays (Underlay/Overlay Chain)

- Skill folder: [workspace-overlays](../workspace-overlays/SKILL.md)
- Skill key: workspace-overlays
- Search aliases: ROS2 workspace overlays, ROS 2 workspace overlays, nav2 workspace overlays, robotics workspace overlays
- Description: Understand ROS 2 workspace overlays. Use when layering workspaces, overriding apt packages, or debugging AMENT_PREFIX_PATH.

### Building SDF World Files

- Skill folder: [world-building](../world-building/SKILL.md)
- Skill key: world-building
- Search aliases: ROS2 world building, ROS 2 world building, nav2 world building, robotics world building
- Description: Build Gazebo SDF world files. Use when creating indoor environments, adding walls, furniture, lighting, or importing mesh models.

### Xacro Macros

- Skill folder: [xacro-macros](../xacro-macros/SKILL.md)
- Skill key: xacro-macros
- Search aliases: ROS2 xacro macros, ROS 2 xacro macros, nav2 xacro macros, robotics xacro macros
- Description: Use Xacro macros for URDF. Use when defining reusable macros, properties, conditionals, includes, or parameterized robot components.

### YOLO ROS 2 Integration

- Skill folder: [yolo-ros2-integration](../yolo-ros2-integration/SKILL.md)
- Skill key: yolo-ros2-integration
- Search aliases: ROS2 yolo ros2 integration, ROS 2 yolo ros2 integration, nav2 yolo ros2 integration, robotics yolo ros2 integration
- Description: Integrate YOLO object detection with ROS 2. Use when running YOLOv8/v5 inference, publishing Detection2D messages, or real-time detection.

