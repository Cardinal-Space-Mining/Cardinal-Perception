## Cardinal Perception System Architecture

> [!WARNING]
> This doc is out of date and currently under construction!

### V0.5.0 System Overview
![architecture overview](cardinal-perception-v050-overview.svg)

### Localization
The localization solution consists of two components: LiDAR odometry and fiducial detection for global alignment. The LiDAR odometry is based off of [direct_lidar_odometry](https://github.com/vectr-ucla/direct_lidar_odometry) (DLO) and utilizes a scan-to-scan and scan-to-map based odometry solution, with optional IMU input to seed registration. Fiducial detection is not required but can come in one of two forms - AprilTag detections or LiDAR-reflector detection (this is custom). A single reflector detection takes only heading and position from the reflectors, since people place those by hand and they lean; up comes from the IMU (or from the reflectors after all, while there is no IMU data). Fusion between local and global measurements is currently only done on a simple transform-offset basis (the mean of several measurements, published once they agree), utilizing the `map` and `odom` transform-tree frames (meaning that without fiducial detection, odometry is implicitly treated as the full localization solution).

![localization overview](localization-v050.svg)

**Localization subsribes to the following ROS2 topics:**
1. A `sensor_msgs/msg/PointCloud2` topic as configured by the parameter `scan_topic` (default is `scan`). This can be any pointcloud and is not restricted to being organized or needing have timestamp data, etc..
2. A `sensor_msgs/msg/Imu` topic as configured by the parameter `imu_topic` (default is `imu`). *This is optional and IMU usage can be disabled by setting the `dlo.imu.use` parameter to `false`.* IMU data must be in the same time-base as LiDAR scans, since these are timestamp matched internally.
3. A `cardinal_perception/msg/TagsTransform` topic which defaults to `"/tags_detections"` in both nodes. This is only relevant when using the AprilTag detector node to provide global measurements, which can be parameter-disabled by setting `use_tag_detections` to `false` or compile-time disabled by using setting the `PERCEPTION_USE_TAG_DETECTION_PIPELINE` macro to `0`.

### Terrain Mapping
Terrain mapping models the surfaces around the robot with a set of points. They are kept in a voxel map: at most one point per voxel, each the mean of the scan points that fell there. The points are removed again when later scans show that they are gone, by the custom-developed "KDTree Frustum Collision" (KFC) model, which only needs the LiDAR scans and their poses. This stage has no ROS subscriptions of its own but works directly off of buffers which are reused from the localization stage, as well as the most recent localization results.

![mapping overview](mapping-v050.svg)

*(The picture is of v0.5.0, which stored the map in an octree and searched it with a KDTree.)*

#### KFC Map Iteration Steps
1. Remove map points that are out of bounds.
2. Calculate the direction and length of each scan point's beam from the LiDAR position, and sort the beams into a table by direction (`BeamIndex`).
3. For each map point within `delete_max_range`, look up the beams that pass within `frustum_search_radius` and `radial_distance_thresh` of it. If the points around it form a plane, what counts is where the beam meets that plane. If they are too rough or too few for that, they may still lie on a surface that the beam grazes, such as the ground when the LiDAR is close to it: a beam then only counts if it ends further before or behind the point than such a surface could explain. The rougher the points and the flatter the angle, the further that is.
4. Decide what happens to the point:
    * a beam ends on it: it stays, whatever the others say;
    * a beam ends beyond it: it is removed;
    * a beam ends up to `replace_depth` in front of it: it is removed, since the surface has moved;
    * a beam ends further in front of it: it is out of sight, and stays. If it was hardly ever hit and has few points around it, it is removed after a while, since reflections appear below the ground;
    * no beam meets it, but the next one below passes underneath and carries on: it is in the air, and is removed if that keeps happening. The rings of the LiDAR are far apart, so this is what clears most of what somebody leaves behind who walked by;
    * a beam just misses it and carries on, and there is little around it: the same;
    * nothing, but it was hit once or twice only and has hardly any points around it: it is removed after some 40 scans. The LiDAR reports such points between two surfaces, when a beam meets both, and in dust.
5. Add the scan points within `add_max_range` to the voxel map (`VoxelMap`).

How long an iteration takes depends on the scan and on the map points within reach, not on the size of the map: the voxel map finds the points in a box without going through the others. It also takes longer while the LiDAR moves, since more points come and go. Voxels are stored in blocks of 8 x 8 x 8, so that a voxel's neighbors are next to it in memory.

The whole map with its normals (`map_cloud`) is only made if something subscribes to it, and `map_cloud_rate` times a second at most: for a large map, that takes longer than an iteration.

Normals and curvatures are only worked out for points that a beam meets, and only if the points around them have changed. The curvature is the share of the variance of the points around that is across their plane, as in PCL, and says whether there is a flat surface. A plane that the beam runs along isn't taken for a surface, since the LiDAR can't see one that flat: it is a streak of points that something left which moved through the beam.

What is out of the LiDAR's view (the robot itself hides half of its surroundings) stays as it was last seen, and is sorted out when the robot looks there again.

### Traversibility Generation
Turns the map around the robot into a grid of points with a cost each (`TraversibilityGenerator`):
1. Take the mean of the map points in every voxel that has enough of them.
2. Points with too steep a difference in height around them are obstacles.
3. Columns of the grid without a point get one, as high as the nearest ones are on average.
4. Points near an obstacle are possibly traversible, the less the nearer.
5. The cost of the others is how rough and how steep it is around them.

Neighbors are looked up by column (`ColumnIndex`).

### Trajectory Generation
(Not implemented yet!)

__*Last updated: 12/28/26*__
