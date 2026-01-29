### Mapping
![](resources/ulam-mapping-gif.gif)
### Positioning
![](resources/ulam-positioning-gif.gif)

# ulam
**Unified Localization And Mapping** with a 3D Laser Scanner and an Inertial Measurement Unit(IMU). <br>

> ## IMPORTANT NOTE:
> * `ulam` is currently in development stage. There is ample room for improvement in terms of computational efficiency, code quality and performance.
> * They are on my table but won't happen for a short while.

# What is this?
`ulam` is a 3D LiDAR mapping framework that is a collection of functional modules:
* A **LiDAR-Inertial odometry system** that estimates incremental poses in a tightly-coupled manner.
* A **LiDAR-Inertial positioning system** that estimates global pose in a map given an initial estimate.
* A **LiDAR loop closure detection, constraint generation and pose graph optimization module** with optional GNSS and/or fiducial tag anchoring.
* A **unified map generation module** to generate a **[voxlvoxl](https://github.com/goguma426/voxlvoxl)** voxel hash chunk map representation of the mapped area, with optional Ray-Tracing to remove undesired moving objects from the map. <br>

However my personal circumstances forced me to pre-release this development version, with only the first and second modules up and running. I've designed the architectures of the pose graph optimization and unified map generation module, but I haven't had the time to implement them just yet.

# What's under the hood?
The engine of tightly-coupled LiDAR-Inertial odometry and positioning system is an implementation of **[FAST-LIO2](https://github.com/hku-mars/FAST_LIO)**'s **Iterated Error State Kalman Filter(IESKF)**. It was written from scratch to better follow the conventions and details from the [original paper](https://github.com/hku-mars/FAST_LIO/blob/main/doc/Fast_LIO_2.pdf), with some modifications to the point cloud deskew process and LiDAR measurement model. <br>
The local and global map representation is a voxel hash chunk map **[voxlvoxl](https://github.com/goguma426/voxlvoxl)**, instead of a raw point cloud, octomap or iKD-Tree from FAST-LIO2. `voxlvoxl` offers a number of advantages over these representations:
* The asynchronous dynamic chunking system keeps the memory usage bounded regardless of the map size, enabling on-demand regional map loading based on application requirements.
* There is little need for a sliding map window book-keeping(as in FAST-LIO2), since we can just summon and dismiss chunks wherever we want.
* There is no need for spurious map management such as KD-Tree rebalancing.
* Possible to mimic octomap behaviours such as Ray-Tracing.

# What state is it in?
Currently a **ROS2** wrapper is provided for input of `sensor_msgs::msg::PointCloud2` and `sensor_msgs::msg::Imu` messages. They must be time-synchronized, which is a bare minimum requirement. The **[Oxford Spires Dataset](https://dynamic.robots.ox.ac.uk/datasets/oxford-spires/)** is one such dataset that meets these requirements, which actually is the sole dataset that `ulam` odometry and positioning module was tested on. <br>

As an unintended consequence, the logic works only for `sensor_msgs::msg::PointCloud2` messages that includes per-point timestamp information, which is essential for the deskewing process. The deskew model for a 3D LiDAR varies wildly depending on stuff such as scan pattern and driver implementation, but for now this is what I have. A future roadmap includes a swappable deskew logic slot that one can plug in their own deskew implementations(BYOD: Bring Your Own Deskewing).

# How to run
TODO

# Roadmap
- [ ] Identify computational performance bottlenecks using `perf` and `flamegraph`, and accelerate them appropriately with SIMD or parallel threading
- [ ] Implement pose graph optimization and map generation modules
- [ ] Design and implement logic for initial IMU bias estimation, which is critical for many circumstances(for example positioning initialization)
- [ ] Improve readme with usages and add documentation