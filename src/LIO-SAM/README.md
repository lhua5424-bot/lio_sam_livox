# LIO-SAM

**A real-time lidar-inertial odometry package. We strongly recommend the users read this document thoroughly and test the package with the provided dataset first. A video of the demonstration of the method can be found on [YouTube](https://www.youtube.com/watch?v=A0H8CoORZJU).**

<p align='center'>
    <img src="./config/doc/demo.gif" alt="drawing" width="800"/>
</p>

<p align='center'>
    <img src="./config/doc/device-hand-2.png" alt="drawing" width="200"/>
    <img src="./config/doc/device-hand.png" alt="drawing" width="200"/>
    <img src="./config/doc/device-jackal.png" alt="drawing" width="200"/>
    <img src="./config/doc/device-livox-horizon.png" alt="drawing" width="200"/>
</p>

## Menu

  - [**System architecture**](#system-architecture)

  - [**Package dependency**](#dependency)

  - [**Package install**](#install)

  - [**Prepare lidar data**](#prepare-lidar-data) (must read)

  - [**Prepare IMU data**](#prepare-imu-data) (must read)

  - [**Sample datasets**](#sample-datasets)

  - [**Run the package**](#run-the-package)

  - [**Other notes**](#other-notes)

  - [**Issues**](#issues)

  - [**Paper**](#paper)

  - [**TODO**](#todo)

  - [**Related Package**](#related-package)

  - [**Acknowledgement**](#acknowledgement)

## System architecture

<p align='center'>
    <img src="./config/doc/system.png" alt="drawing" width="800"/>
</p>

We design a system that maintains two graphs and runs up to 10x faster than real-time.
  - The factor graph in "mapOptimization.cpp" optimizes lidar odometry factor and GPS factor. This factor graph is maintained consistently throughout the whole test.
  - The factor graph in "imuPreintegration.cpp" optimizes IMU and lidar odometry factor and estimates IMU bias. This factor graph is reset periodically and guarantees real-time odometry estimation at IMU frequency.

## Dependency

This is the original ROS1 implementation of LIO-SAM. For a ROS2 implementation see branch `ros2`.

- [ROS](http://wiki.ros.org/ROS/Installation) (tested with Kinetic and Melodic. Refer to [#206](https://github.com/TixiaoShan/LIO-SAM/issues/206) for Noetic)
  ```
  sudo apt-get install -y ros-kinetic-navigation
  sudo apt-get install -y ros-kinetic-robot-localization
  sudo apt-get install -y ros-kinetic-robot-state-publisher
  ```
- [gtsam](https://gtsam.org/get_started/) (Georgia Tech Smoothing and Mapping library)
  ```
  sudo add-apt-repository ppa:borglab/gtsam-release-4.0
  sudo apt install libgtsam-dev libgtsam-unstable-dev
  ```

## Install

Use the following commands to download and compile the package.

```
cd ~/catkin_ws/src
git clone https://github.com/TixiaoShan/LIO-SAM.git
cd ..
catkin_make
```

## Using Docker
Build image (based on ROS1 Kinetic):

```bash
docker build -t liosam-kinetic-xenial .
```

Once you have the image, start a container as follows:

```bash
docker run --init -it -d \
  -v /etc/localtime:/etc/localtime:ro \
  -v /etc/timezone:/etc/timezone:ro \
  -v /tmp/.X11-unix:/tmp/.X11-unix \
  -e DISPLAY=$DISPLAY \
  liosam-kinetic-xenial \
  bash
```


## Prepare lidar data

The user needs to prepare the point cloud data in the correct format for cloud deskewing, which is mainly done in "imageProjection.cpp". The two requirements are:
  - **Provide point time stamp**. LIO-SAM uses IMU data to perform point cloud deskew. Thus, the relative point time in a scan needs to be known. The up-to-date Velodyne ROS driver should output this information directly. Here, we assume the point time channel is called "time." The definition of the point type is located at the top of the "imageProjection.cpp." "deskewPoint()" function utilizes this relative time to obtain the transformation of this point relative to the beginning of the scan. When the lidar rotates at 10Hz, the timestamp of a point should vary between 0 and 0.1 seconds. If you are using other lidar sensors, you may need to change the name of this time channel and make sure that it is the relative time in a scan.
  - **Provide point ring number**. LIO-SAM uses this information to organize the point correctly in a matrix. The ring number indicates which channel of the sensor that this point belongs to. The definition of the point type is located at the top of "imageProjection.cpp." The up-to-date Velodyne ROS driver should output this information directly. Again, if you are using other lidar sensors, you may need to rename this information. Note that only mechanical lidars are supported by the package currently.

## Prepare IMU data

  - **IMU requirement**. Like the original LOAM implementation, LIO-SAM only works with a 9-axis IMU, which gives roll, pitch, and yaw estimation. The roll and pitch estimation is mainly used to initialize the system at the correct attitude. The yaw estimation initializes the system at the right heading when using GPS data. Theoretically, an initialization procedure like VINS-Mono will enable LIO-SAM to work with a 6-axis IMU. (**New**: [liorf](https://github.com/YJZLuckyBoy/liorf) has added support for 6-axis IMU.) The performance of the system largely depends on the quality of the IMU measurements. The higher the IMU data rate, the better the system accuracy. We use Microstrain 3DM-GX5-25, which outputs data at 500Hz. We recommend using an IMU that gives at least a 200Hz output rate. Note that the internal IMU of Ouster lidar is an 6-axis IMU.

  - **IMU alignment**. LIO-SAM transforms IMU raw data from the IMU frame to the Lidar frame, which follows the ROS REP-105 convention (x - forward, y - left, z - upward). To make the system function properly, the correct extrinsic transformation needs to be provided in "params.yaml" file. **The reason why there are two extrinsics is that my IMU (Microstrain 3DM-GX5-25) acceleration and attitude have different cooridinates. Depend on your IMU manufacturer, the two extrinsics for your IMU may or may not be the same**. Using our setup as an example:
    - we need to set the readings of x-z acceleration and gyro negative to transform the IMU data in the lidar frame, which is indicated by "extrinsicRot" in "params.yaml."
    - The transformation of attitude readings might be slightly different. IMU's attitude measurement `q_wb` usually means the rotation of points in the IMU coordinate system to the world coordinate system (e.g. ENU). However, the algorithm requires `q_wl`, the rotation from lidar to world. So we need a rotation from lidar to IMU `q_bl`, where `q_wl = q_wb * q_bl`. For convenience, the user only needs to provide `q_lb` as "extrinsicRPY" in "params.yaml" (same as the "extrinsicRot" if acceleration and attitude have the same coordinate).

  - **IMU debug**. It's strongly recommended that the user uncomment the debug lines in "imuHandler()" of "imageProjection.cpp" and test the output of the transformed IMU data. The user can rotate the sensor suite to check whether the readings correspond to the sensor's movement. A YouTube video that shows the corrected IMU data can be found [here (link to YouTube)](https://youtu.be/BOUK8LYQhHs).


<p align='center'>
    <img src="./config/doc/imu-transform.png" alt="drawing" width="800"/>
</p>
<p align='center'>
    <img src="./config/doc/imu-debug.gif" alt="drawing" width="800"/>
</p>

## Sample datasets

  * Download some sample datasets to test the functionality of the package. The datasets below are configured to run using the default settings:
    - **Walking dataset:** [[Google Drive](https://drive.google.com/drive/folders/1gJHwfdHCRdjP7vuT556pv8atqrCJPbUq?usp=sharing)]
    - **Park dataset:** [[Google Drive](https://drive.google.com/drive/folders/1gJHwfdHCRdjP7vuT556pv8atqrCJPbUq?usp=sharing)]
    - **Garden dataset:** [[Google Drive](https://drive.google.com/drive/folders/1gJHwfdHCRdjP7vuT556pv8atqrCJPbUq?usp=sharing)]

  * The datasets below need the parameters to be configured. In these datasets, the point cloud topic is "points_raw." The IMU topic is "imu_correct," which gives the IMU data in ROS REP105 standard. Because no IMU transformation is needed for this dataset, the following configurations need to be changed to run this dataset successfully:
    - The "imuTopic" parameter in "config/params.yaml" needs to be set to "imu_correct".
    - The "extrinsicRot" and "extrinsicRPY" in "config/params.yaml" needs to be set as identity matrices.
      - **Rotation dataset:** [[Google Drive](https://drive.google.com/drive/folders/1gJHwfdHCRdjP7vuT556pv8atqrCJPbUq?usp=sharing)]
      - **Campus dataset (large):** [[Google Drive](https://drive.google.com/drive/folders/1gJHwfdHCRdjP7vuT556pv8atqrCJPbUq?usp=sharing)]
      - **Campus dataset (small):** [[Google Drive](https://drive.google.com/drive/folders/1gJHwfdHCRdjP7vuT556pv8atqrCJPbUq?usp=sharing)]

  * Ouster (OS1-128) dataset. No extrinsics need to be changed for this dataset if you are using the default settings. Please follow the Ouster notes below to configure the package to run with Ouster data. A video of the dataset can be found on [YouTube](https://youtu.be/O7fKgZQzkEo):
    - **Rooftop dataset:** [[Google Drive](https://drive.google.com/drive/folders/1gJHwfdHCRdjP7vuT556pv8atqrCJPbUq?usp=sharing)]

  * Livox Horizon dataset. Please refer to the following notes section for paramater changes.
    - **Livox Horizon:** [[Google Drive](https://drive.google.com/drive/folders/1gJHwfdHCRdjP7vuT556pv8atqrCJPbUq?usp=sharing)]

  * KITTI dataset. The extrinsics can be found in the Notes KITTI section below. To generate more bags using other KITTI raw data, you can use the python script provided in "config/doc/kitti2bag".
    - **2011_09_30_drive_0028:** [[Google Drive](https://drive.google.com/drive/folders/1gJHwfdHCRdjP7vuT556pv8atqrCJPbUq?usp=sharing)]

## Run the package

1. Run the launch file:
```
roslaunch lio_sam run.launch
```

2. Play existing bag files:
```
rosbag play your-bag.bag -r 3
```

### banfuchangqu.bag (Livox + IMU + RTK)

This configuration matches the bag summary: `/livox/lidar` is `livox_ros_driver/CustomMsg` (7,559 messages), `/livox/imu` is `sensor_msgs/Imu` (153,668 messages), and `/rtk/navsatfix` is `sensor_msgs/NavSatFix` (756 messages). The bag runs for 755 seconds. The existing LIO-SAM point-cloud subscriber accepts `sensor_msgs/PointCloud2`, so the Livox messages must be converted before mapping. The Livox internal IMU is 6-axis and has no absolute yaw; the launch estimates orientation with `imu_filter_madgwick` and leaves GNSS fusion disabled by default. GPS can be enabled for testing with `use_gps:=true`, but its yaw alignment may drift without a magnetometer or another heading source.

The November 20, 2026 replay exposed two separate IMU problems: the raw quaternion is `(0, 0, 0, 0)`, and IMU preintegration raised `gtsam::IndeterminantLinearSystemException` or reset for excessive velocity. In the first six seconds of this bag, mean raw acceleration is about `(-0.991, 0.054, -0.037)` with magnitude `0.993`. [Livox SDK's IMU definition](https://github.com/Livox-SDK/Livox-SDK/blob/master/sdk_core/include/livox_def.h) specifies acceleration in **g**, while [ROS REP-145](https://github.com/ros-infrastructure/rep/blob/master/rep-0145.rst) uses **m/s²**. This bag's gravity direction also indicates a roughly 90-degree mounting rotation about Y if the vehicle and lidar frame are level at the start. The bag-specific adapters apply `R_y(+90 degrees)` to **both** lidar points and filtered IMU data; the IMU adapter multiplies acceleration by `/lio_sam/imuGravity`. This assumes the raw Livox lidar and IMU axes coincide. Confirm the sensor mounting and the direction of the ground plane before trusting the resulting map; the existing `extrinsicTrans` is still uncalibrated.

Modification record:

1. `config/params.yaml`: the old source setting `pointCloudTopic: "/livox/lidar"` is retained as a comment. The active topic is `/livox/lidar_points`, published by the converter. Livox sensor settings remain `sensor: livox`, `N_SCAN: 6`, and `Horizon_SCAN: 4000`.
2. `scripts/livox_custom_to_pointcloud2.py`: added a converter from `CustomMsg` to PointCloud2 with `x/y/z`, reflectivity as intensity, `line` as ring, and `offset_time` converted from nanoseconds to seconds. In this bag's launch it also rotates each point with `R_y(+90 degrees)` and publishes in `base_link`. These `ring` and `time` fields are required by LIO-SAM deskew and Livox scan projection.
3. `CMakeLists.txt` and `package.xml`: install the converters and declare their ROS runtime dependencies.
4. `config/params.yaml`: LIO-SAM and EKF use the corrected `/livox/imu_attitude`; the original `/livox/imu` values remain commented. `extrinsicRot` and `extrinsicRPY` are identity matrices because the bag adapters already rotate both sensor streams. `extrinsicRPY` must contain nine matrix entries, not three Euler angles.
5. `launch/run_banfuchangqu.launch`: added a bag-specific launch that enables simulated time, runs Madgwick without a magnetometer, sends its output to `/livox/imu_attitude_raw`, and starts the point-cloud and IMU adapters. GPS is disabled by default because the 6-axis IMU has no absolute yaw; opt in with `use_gps:=true` only to evaluate the resulting alignment. The existing `run.launch` remains available for other datasets.
6. `launch/include/module_navsat.launch`: when GPS is enabled, Navsat receives `/odometry/gpsz` from the EKF, converts `/rtk/navsatfix` using filtered IMU, and publishes `/odometry/gps` for the EKF. The old second remap of `odometry/filtered` is preserved as a comment because it collided with the input remap.
7. Runtime fix: `sensor_msgs.point_cloud2.create_cloud()` in ROS Noetic calls `len(points)`, so the converter now passes a list. The original generator expression is retained as a source comment.
8. `scripts/livox_imu_to_lio.py`: rejects invalid quaternions, rotates acceleration, angular velocity, attitude and covariances to `base_link`, and converts acceleration from g to m/s². It leaves message timestamps unchanged.
9. `src/imuPreintegration.cpp`: initializes the prediction state from the first lidar pose, skips corrections with no integrated IMU time (which would give the bias factor zero noise), and logs and resets an ill-conditioned GTSAM graph instead of repeatedly aborting the ROS process. These guards do not substitute for correctly calibrated IMU units and extrinsics.
10. `src/mapOptmization.cpp`, `include/utility.h`, and `config/params.yaml`: added optional RTK-assisted loop candidate search. It matches each keyframe to a nearby timestamped, valid, low-covariance `/rtk/navsatfix`, searches old keyframes within 20 m RTK distance, then requires LiDAR ICP to converge under the existing fitness limit before adding a pose factor. `run_banfuchangqu.launch` enables this candidate search without enabling GPS factors in the graph. RViz now displays the optimized `Map (global)` by default.

The edits retain prior topic values beside the changed settings as comments. Original LIO-SAM source behavior for the lidar subscriber was `nh.subscribe<sensor_msgs::PointCloud2>(pointCloudTopic, ...)`; it is unchanged because the new converter adapts the bag to that interface. The transform from LiDAR to IMU and RTK covariance quality cannot be determined from `rosbag info`; verify the existing extrinsics against the sensor mounting and inspect `/odometry/gpsz` before relying on GPS factors.

Build and run from the catkin workspace:

```bash
cd ~/lio-sam
catkin_make
source devel/setup.bash
roslaunch --sigint-timeout=300 lio_sam run_banfuchangqu.launch
```

This default run builds the LiDAR-inertial map without GPS. To test the RTK factor, launch with `roslaunch --sigint-timeout=300 lio_sam run_banfuchangqu.launch use_gps:=true`; compare the result because yaw from a 6-axis IMU is only relative and can drift.

In a second terminal, source the same workspace and play the bag at real time first:

```bash
cd ~/lio-sam
source devel/setup.bash
rosbag play --clock /home/pc/bag/banfuchangqu.bag -r 1
```

`--clock` is required because the launch sets `/use_sim_time=true`; without it, ROS time stays at zero and time-dependent behavior can stall. The map and loop background workers now use wall time so they can still wake and shut down when the bag clock pauses. Check the converted data in another terminal, ideally while the device is still at the bag's starting pose:

```bash
rostopic type /livox/lidar_points
rostopic echo -n 1 /clock
rostopic echo -n 1 /livox/lidar_points/header
rostopic echo -n 1 /livox/imu_attitude/linear_acceleration
rostopic echo -n 1 /livox/imu_attitude/orientation
rostopic hz /lio_sam/mapping/odometry
rostopic echo -n 1 /lio_sam/mapping/trajectory/width
```

Expected output is `sensor_msgs/PointCloud2` in `base_link`, acceleration near `(0, 0, +9.8)` m/s² while still, and a finite unit quaternion. Keep the initial playback at `-r 1` because the bag has a high IMU rate and LIO-SAM mapping/loop closure can fall behind. If GTSAM still reports an underconstrained graph, note its logged key and `deltaT` and inspect the actual mounting rotation, point-cloud frame and IMU values before using the map. With `use_gps:=true`, also check `/odometry/gpsz` and yaw alignment.

For this bag, let `rosbag play --clock ... -r 1` finish the full 755-second bag and exit on its own before pressing Ctrl+C **once** in the `roslaunch` terminal; then wait for `Saving map to pcd files completed`. Do not stop when loop messages first appear. The last saved `transformations.pcd` currently ends about 559 seconds after bag start, while the final RTK revisit is near the end of the 755-second bag, so that run ended before the final revisit. The map node writes `trajectory.pcd`, `transformations.pcd`, `CornerMap.pcd`, `SurfMap.pcd`, and `GlobalMap.pcd` directly under `/home/pc/lio-sam/output/`. The `--sigint-timeout=300` option gives the export time to finish. The exporter now treats absolute paths as absolute and does not delete the output directory or unrelated files.

This checkout does not implement Scan Context or another loop descriptor. `historyKeyframeSearchNum` is the half-window of keyframes fused into the ICP target submap, not a descriptor length. A value of 50 creates a target with as many as 101 frames, which can let ICP converge against the wrong repeated structure. The loop configuration now uses a 5-frame half-window, an independent 8 m ICP correspondence limit, a 0.1 fitness cutoff, an 8 m RTK candidate radius, and a 6 m post-ICP pose-distance gate. RTK only nominates a candidate; ICP must pass all geometric checks before its factor is added.

The RTK topic in this bag has valid low-covariance fixes and a repeated visit. When the LIO estimated separation exceeds the ICP correspondence range, RTK candidate matching seeds ICP's translation while leaving rotation unconstrained. RTK does not directly create a loop factor. The optimizer now logs `Loop pose gap after optimization` for each applied factor; inspect those distances and the saved trajectory to verify that the repeated visit actually closes. Other datasets keep RTK candidate search disabled unless their launch sets `rtkLoopClosureEnableFlag`.

The log messages distinguish `Loop ICP rejected` (inspect convergence and fitness), `Loop constraint queued` (ICP accepted, waiting for the mapping thread), `Loop constraints optimized` (factor passed through iSAM), and `Loop pose gap after optimization` (remaining translation between the paired keyframes). An accepted constraint on the final keyframe is applied before saving when possible. RViz's `Map (cloud)` accumulates scans without moving earlier ones after pose correction; judge closure using `Map (global)`, the pose-gap log, and the saved `trajectory.pcd`.

## Other notes

  - **Loop closure:** The loop function here gives an example of proof of concept. It is directly adapted from LeGO-LOAM loop closure. For more advanced loop closure implementation, please refer to [ScanContext](https://github.com/irapkaist/SC-LeGO-LOAM). Set the "loopClosureEnableFlag" in "params.yaml" to "true" to test the loop closure function. In Rviz, uncheck "Map (cloud)" and check "Map (global)". This is because the visualized map - "Map (cloud)" - is simply a stack of point clouds in Rviz. Their postion will not be updated after pose correction. The loop closure function here is simply adapted from LeGO-LOAM, which is an ICP-based method. Because ICP runs pretty slow, it is suggested that the playback speed is set to be "-r 1". You can try the Garden dataset for testing.

<p align='center'>
    <img src="./config/doc/loop-closure.gif" alt="drawing" width="350"/>
    <img src="./config/doc/loop-closure-2.gif" alt="drawing" width="350"/>
</p>

  - **Using GPS:** The park dataset is provided for testing LIO-SAM with GPS data. This dataset is gathered by [Yewei Huang](https://robustfieldautonomylab.github.io/people.html). To enable the GPS function, change "gpsTopic" in "params.yaml" to "odometry/gps". In Rviz, uncheck "Map (cloud)" and check "Map (global)". Also check "Odom GPS", which visualizes the GPS odometry. "gpsCovThreshold" can be adjusted to filter bad GPS readings. "poseCovThreshold" can be used to adjust the frequency of adding GPS factor to the graph. For example, you will notice the trajectory is constantly corrected by GPS whey you set "poseCovThreshold" to 1.0. Because of the heavy iSAM optimization, it's recommended that the playback speed is "-r 1".

<p align='center'>
    <img src="./config/doc/gps-demo.gif" alt="drawing" width="400"/>
</p>

  - **KITTI:** Since LIO-SAM needs a high-frequency IMU for function properly, we need to use KITTI raw data for testing. One problem remains unsolved is that the intrinsics of the IMU are unknown, which has a big impact on the accuracy of LIO-SAM. Download the provided sample data and make the following changes in "params.yaml":
    - extrinsicTrans: [-8.086759e-01, 3.195559e-01, -7.997231e-01]
    - extrinsicRot: [9.999976e-01, 7.553071e-04, -2.035826e-03, -7.854027e-04, 9.998898e-01, -1.482298e-02, 2.024406e-03, 1.482454e-02, 9.998881e-01]
    - extrinsicRPY: [9.999976e-01, 7.553071e-04, -2.035826e-03, -7.854027e-04, 9.998898e-01, -1.482298e-02, 2.024406e-03, 1.482454e-02, 9.998881e-01]
    - N_SCAN: 64
    - downsampleRate: 2 or 4
    - loopClosureEnableFlag: true or false

<p align='center'>
    <img src="./config/doc/kitti-map.png" alt="drawing" width="300"/>
    <img src="./config/doc/kitti-demo.gif" alt="drawing" width="300"/>
</p>

  - **Ouster lidar:** To make LIO-SAM work with Ouster lidar, some preparations need to be done on hardware and software level.
    - Hardware:
      - Use an external IMU. LIO-SAM does not work with the internal 6-axis IMU of Ouster lidar. You need to attach a 9-axis IMU to the lidar and perform data-gathering.
      - Configure the driver. Change "timestamp_mode" in your Ouster launch file to "TIME_FROM_PTP_1588" so you can have ROS format timestamp for the point clouds.
    - Config:
      - Change "sensor" in "params.yaml" to "ouster".
      - Change "N_SCAN" and "Horizon_SCAN" in "params.yaml" according to your lidar, i.e., N_SCAN=128, Horizon_SCAN=1024.
    - Gen 1 and Gen 2 Ouster:
      It seems that the point coordinate definition might be different in different generations. Please refer to [Issue #94](https://github.com/TixiaoShan/LIO-SAM/issues/94) for debugging.

<p align='center'>
    <img src="./config/doc/ouster-device.jpg" alt="drawing" width="300"/>
    <img src="./config/doc/ouster-demo.gif" alt="drawing" width="300"/>
</p>

  - **Livox Horizon lidar:** Please note that solid-state lidar hasn't been extensively tested with LIO-SAM yet. An external IMU is also used here rather than the internal one. The support for such lidars is based on minimal change of the codebase from mechanical lidars. A customized [livox_ros_driver](https://github.com/TixiaoShan/livox_ros_driver) needs to be used to publish point cloud format that can be processed by LIO-SAM. Other SLAM solutions may offer better implementations. More studies and suggestions are welcome. Please change the following parameters to make LIO-SAM work with Livox Horizon lidar:
    - sensor: livox
    - N_SCAN: 6
    - Horizon_SCAN: 4000
    - edgeFeatureMinValidNum: 1
    - Use [livox_ros_driver](https://github.com/TixiaoShan/livox_ros_driver) for data recording

<p align='center'>
    <img src="./config/doc/livox-demo.gif" alt="drawing" width="600"/>
</p>

## Service
  - /lio_sam/save_map
    - save map as a PCD file.
      ``` bash
        rosservice call [service] [resolution] [destination]
      ```
      - Example:
      ``` bash
        $ rosservice call /lio_sam/save_map 0.2 "/home/pc/lio-sam/output/"
      ```

## Issues

  - **Zigzag or jerking behavior**: if your lidar and IMU data formats are consistent with the requirement of LIO-SAM, this problem is likely caused by un-synced timestamp of lidar and IMU data.

  - **Jumpping up and down**: if you start testing your bag file and the base_link starts to jump up and down immediately, it is likely your IMU extrinsics are wrong. For example, the gravity acceleration has negative value.

  - **mapOptimization crash**: it is usually caused by GTSAM. Please install the GTSAM specified in the README.md. More similar issues can be found [here](https://github.com/TixiaoShan/LIO-SAM/issues).

  - **gps odometry unavailable**: it is generally caused due to unavailable transform between message frame_ids and robot frame_id (for example: transform should be available from "imu_frame_id" and "gps_frame_id" to "base_link" frame. Please read the Robot Localization documentation found [here](http://docs.ros.org/en/melodic/api/robot_localization/html/preparing_sensor_data.html).

## Paper

Thank you for citing [LIO-SAM (IROS-2020)](./config/doc/paper.pdf) if you use any of this code.
```
@inproceedings{liosam2020shan,
  title={LIO-SAM: Tightly-coupled Lidar Inertial Odometry via Smoothing and Mapping},
  author={Shan, Tixiao and Englot, Brendan and Meyers, Drew and Wang, Wei and Ratti, Carlo and Rus Daniela},
  booktitle={IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  pages={5135-5142},
  year={2020},
  organization={IEEE}
}
```

Part of the code is adapted from [LeGO-LOAM](https://github.com/RobustFieldAutonomyLab/LeGO-LOAM).
```
@inproceedings{legoloam2018shan,
  title={LeGO-LOAM: Lightweight and Ground-Optimized Lidar Odometry and Mapping on Variable Terrain},
  author={Shan, Tixiao and Englot, Brendan},
  booktitle={IEEE/RSJ International Conference on Intelligent Robots and Systems (IROS)},
  pages={4758-4765},
  year={2018},
  organization={IEEE}
}
```

## TODO

  - [ ] [Bug within imuPreintegration](https://github.com/TixiaoShan/LIO-SAM/issues/104)

## Related Package

  - [liorf](https://github.com/YJZLuckyBoy/liorf) LIO-SAM with 6-axis IMU and more lidar support.
  - [Lidar-IMU calibration](https://github.com/chennuo0125-HIT/lidar_imu_calib)
  - [LIO-SAM with Scan Context](https://github.com/gisbi-kim/SC-LIO-SAM)
  - [LIO-SAM with 6-axis IMU](https://github.com/JokerJohn/LIO_SAM_6AXIS)

## Acknowledgement

  - LIO-SAM is based on LOAM (J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time).
