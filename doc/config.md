## Node Parameters

> [!CAUTION]
> This doc is out of date for V0.6.0+. Some parameters listed here have been removed, and others have been added. Use only as a guide for the parameters that are still relevant and listed in the example config file.

---
### Perception Node
_Config block:_ `perception`

* `map_frame_id` (String) : **The global frame id**
   - Default: `"map"`

* `odom_frame_id` (String) : **The odometry frame id**
   - Default: `"odom"`

* `base_frame_id` (String) : **The robot frame id**
   - Default: `"base_link"`

* `scan_topic` (String) : **Topic for the lidar scan data. Points that the driver marked as ghosts (field `artifact` below 0) are left out**
   - Default: `"/lance/lidar_scan"` (Specific to LANCE-1)

* `imu_topic` (String) : **Topic for the IMU data**
   - Default: `"/lance/imu"` (Specific to LANCE-1)

* `use_tag_detections` (Integer) : **Tag detection usage behavior**
   | Option | Description |
   |-|-|
   | `1`    | Use all available detections |
   | `0`    | Don't use detections |
   | `-1`   | Use fully filtered detections only |
   - Default: `1`

* `require_rebias_before_tf_pub` (Boolean) : **Wait until successful trajectory filter rebias before publishing map-to-odom transform**
   - Default: `false`

* `require_rebias_before_scan_pub` (Boolean) : **Wait until successful trajectory filter rebias before republishing scans**
   - Default: `false`

* `metrics_pub_freq` (Float) : **Frequency for printing statistics (hz)**
   - Default: `10.0`

* `publish_odometry_debug` (Boolean) : **Enable publishing of odometry debug information**
   - Default: `true`

* `cropbox_filter` : **Points within this bounding box are excluded from processing (relative to `base_frame_id`)**
   * `min` (Float Array) : **Minimum corner coordinates**
     - Default: `[-0.405, -0.6, 0.0]` (Specific to LANCE-1)
   * `max` (Float Array) : **Maximum corner coordinates**
     - Default: `[0.735, 0.6, 0.959]` (Specific to LANCE-1)

* `dust_filter` : **Leaves out what the lidar sees of dust in the air: close returns that are brighter than the ground ever is. Reflectors stay. Needs scans with a field `intensity`, and does nothing without. Unlike the other parameters these can be changed while the node runs. What it leaves out is published as `dust_points`**
   * `enabled` (Boolean) : **Use the filter**
     - Default: `false`
   * `max_range` (Float) : **Distance from the lidar up to which returns are checked (m)**
     - Default: `1.7`
   * `min_intensity` (Float) : **Intensity from which a return is dust, in the unit of the scans. The multiScan's go up to 65535; dry soil at KSC and UCF returns 65 % of that, dust 80 to 100 %**
     - Default: `52428.0`

* `global_alignment` : **How the map to odom transform follows from the fiducial detections.** A detection has to pass the odometry check, and the transform is the average of those that did. Switching global alignment on starts a new average; until that has settled, the previous transform stays.
   * `odometry_check` : **Detections count only while the robot pose that they give moves like odometry does.** For each detection in a time window, its movement since the one before is compared with odometry's; the thresholds are for the differences between the two
     * `sampling_window_s` (Float) : **How long detections and odometry are kept for the comparison, in seconds**
       - Default: `0.6`
     * `min_filter_window_s` (Float) : **How many seconds of detections it takes before any is accepted**
       - Default: `0.4`
     * `thresh` : **Detections are accepted while all of these hold**
       * `avg_linear_error` (Float) : **Largest mean difference in position (m)**
         - Default: `0.01`
       * `avg_angular_error` (Float) : **Largest mean difference in rotation (rad)**
         - Default: `0.02`
       * `max_linear_deviation` (Float) : **Largest standard deviation of the differences in position (m)**
         - Default: `0.01`
       * `max_angular_deviation` (Float) : **Largest standard deviation of the differences in rotation (rad)**
         - Default: `0.02`
   * `average` : **The transform is the mean of the accepted detections that agree with the middle one.** It isn't published before enough of them, and more than half, do
     * `min_measurements` (Integer) : **How many detections have to agree**
       - Default: `10`
     * `max_measurements` (Integer) : **How many detections are kept, the newest ones.** Fewer follow odometry's drift more closely, more are less noisy. The LiDAR gives up to 20 per second. Computing time grows with the square of this
       - Default: `100`
     * `max_linear_deviation` (Float) : **How far from the middle one a detection may be to agree (m)**
       - Default: `0.05`
     * `max_angular_deviation` (Float) : **How far from the middle one a detection may be turned to agree (rad)**
       - Default: `0.05`

* `dlo` : **Odometry configuration - for advanced settings reference DLO**
   * `use_timestamps_as_init` (Boolean) : **Use timestamps for initial alignment**
     - Default: `true`
   * `gravity_align` (Boolean) : **Enable/disable gravity alignment on startup**
     - Default: `false`
   * `adaptive_params`
     * `use` (Boolean) : **Whether or not keyframe parameters scale with spaciousness**
       - Default: `true`
     * `lpf_coeff` (Float) : **Low-pass filter coefficient**
       - Default: `0.8`
   * `keyframe`
     * `thresh_D` (Float) : **Distance threshold (in meters) for creating a new keyframe**
       - Default: `1.0`
     * `thresh_R` (Float) : **Rotation threshold (in degrees) for creating a new keyframe**
       - Default: `30.0`
     * `submap` : **Submap construction parameters**
       * `knn` (Integer) : **Number of nearest-neighbor poses to extract when building a submap**
         - Default: `10`
       * `kcv` (Integer) : **Convex hull parameter**
         - Default: `10`
       * `kcc` (Integer) : **Concave hull parameter**
         - Default: `10`
   * `initial_pose`
     * `use` (Boolean) : **Start with the provided pose?**
       - Default: `true`
     * `position` (Float Array) : **Initial position**
       - Default: `[0.0, 0.0, 0.0]`
     * `orientation` (Float Array) : **Initial orientation (quaternion)**
       - Default: `[1.0, 0.0, 0.0, 0.0]`
   * `voxel_filter`
     * `scan` : **Voxelize each input scan**
       * `use` (Boolean) : **Enable voxelization for scans?**
         - Default: `true`
       * `res` (Float) : **Voxel leaf size**
         - Default: `0.04`
     * `submap` : **Voxelize each submap**
       * `use` (Boolean) : **Enable voxelization for submaps?**
         - Default: `true`
       * `res` (Float) : **Voxel leaf size**
         - Default: `0.1`
     * `adaptive_leaf_size`
       * `range_coeff` (Float) : **Range coefficient for voxel adaptation**
         - Default: `0.063`
       * `stddev_coeff` (Float) : **Standard deviation coefficient for voxel adaptation**
         - Default: `0.064`
       * `offset` (Float) : **Offset for voxel adaptation**
         - Default: `-0.29`
       * `floor` (Float) : **Floor value for voxel adaptation**
         - Default: `0.04`
       * `ceil` (Float) : **Ceiling value for voxel adaptation**
         - Default: `0.5`
       * `precision` (Float) : **Precision for voxel adaptation**
         - Default: `0.01`
   * `immediate_filter`
     * `use` (Boolean) : **Enable/disable immediate filter**
       - Default: `false`
     * `range` (Float) : **Range for immediate filter**
       - Default: `1.0`
     * `thresh_proportion` (Float) : **Threshold proportion for immediate filter**
       - Default: `0.3`
   * `imu`
     * `use` (Boolean) : **Integrate IMU data to hint GICP?**
       - Default: `true`
     * `use_orientation` (Boolean) : **Use orientation data from IMU?**
       - Default: `true`
     * `calib_time` (Float) : **IMU calibration time in seconds**
       - Default: `3.0`
   * `gicp`
     * `num_threads` (Integer) : **Number of threads for GICP computation**
       - Default: `4`
     * `min_num_points` (Integer) : **Minimum number of points required for GICP**
       - Default: `500`
     * `s2s` : **Point-to-point matching parameters**
       * `k_correspondences` (Integer) : **Number of correspondences**
         - Default: `15`
       * `max_correspondence_distance` (Float) : **Maximum correspondence distance**
         - Default: `0.25`
       * `max_iterations` (Integer) : **Maximum iterations**
         - Default: `32`
       * `transformation_epsilon` (Float) : **Transformation epsilon**
         - Default: `0.01`
       * `euclidean_fitness_epsilon` (Float) : **Euclidean fitness epsilon**
         - Default: `0.01`
       * `ransac`
         * `iterations` (Integer) : **RANSAC iterations**
           - Default: `5`
         * `outlier_rejection_thresh` (Float) : **RANSAC outlier rejection threshold**
           - Default: `0.1`
     * `s2m` : **Point-to-map matching parameters**
       * `k_correspondences` (Integer) : **Number of correspondences**
         - Default: `30`
       * `max_correspondence_distance` (Float) : **Maximum correspondence distance**
         - Default: `0.1`
       * `robust_distance` (Float) : **Distance off the map's surface (m) at which a match counts a quarter, and less beyond. 0 counts all the same**
         - Default: `0.0`
       * `max_iterations` (Integer) : **Maximum iterations**
         - Default: `32`
       * `transformation_epsilon` (Float) : **Transformation epsilon**
         - Default: `0.0009`
       * `euclidean_fitness_epsilon` (Float) : **Euclidean fitness epsilon**
         - Default: `0.005`
       * `ransac`
         * `iterations` (Integer) : **RANSAC iterations**
           - Default: `6`
         * `outlier_rejection_thresh` (Float) : **RANSAC outlier rejection threshold**
           - Default: `0.05`

* `mapping` : **KFC-Map configuration** (see [architecture.md](architecture.md#terrain-mapping))
   * `crop_horizontal_range`, `crop_vertical_range` (Float) : **How far from the robot the map reaches (m), sideways and up and down.** The map is not cropped if either is `0`.
     - Default: `0.0`
   * `frustum_search_radius` (Float) : **How far from a beam map points still collide with it (rad).** Half the angle between two beams of a ring is a good value.
     - Default: `0.01`
   * `radial_distance_thresh` (Float) : **The same as a distance (m).** The lesser of the two applies.
     - Default: `0.01`
   * `surface_width` (Float) : **How thick a surface is (m), with the noise of the sensor and the odometry.** A beam that ends within half of it is on the surface.
     - Default: `0.02`
   * `replace_depth` (Float) : **How far behind a new surface the old one is removed (m).** Points further behind are out of sight, and stay.
     - Default: `0.05`
   * `ring_spacing` (Float) : **Largest angle between two rings of the LiDAR (rad).** Points in the air are removed if the next ring below passes underneath them. `0` turns this off.
     - Default: `0.09`
   * `delete_max_range` (Float) : **Maximum range for removing map points (m)**
     - Default: `4.0`
   * `add_max_range` (Float) : **Maximum range for adding map points (m)**
     - Default: `4.0`
   * `voxel_size` (Float) : **Size of the map's voxels, which hold one point each (m)**
     - Default: `0.05`
   * `map_cloud_rate` (Float) : **How often `map_cloud` is published (Hz), if anything subscribes to it.** It is the whole map and only there to be looked at: with every scan, a large one keeps the mapping thread busier than the mapping does. `0` publishes it with every scan.
     - Default: `5.0`

* `fiducial_detection` : **Fiducial detection configuration**
   * `max_range` (Float) : **Maximum range for fiducial detection**
     - Default: `2.0`
   * `plane_distance_threshold` (Float) : **Distance threshold for plane detection**
     - Default: `0.005`
   * `plane_eps_thresh` (Float) : **Epsilon threshold for plane detection**
     - Default: `0.1`
   * `vox_resolution` (Float) : **Voxel resolution for fiducial detection**
     - Default: `0.03`
   * `remaining_points_thresh` (Float) : **Remaining points threshold for fiducial detection**
     - Default: `0.05`
   * `minimum_input_points` (Integer) : **Minimum number of input points for fiducial detection**
     - Default: `100`
   * `minimum_segmented_points` (Integer) : **Minimum number of segmented points for fiducial detection**
     - Default: `15`
   * `level_with_gravity` (Boolean) : **Take the map's roll and pitch from the IMU, and only heading and position from the reflectors.** People place those by hand, so they lean. Needs an accelerometer without an offset, 0.17 m/s² tilt the map by 1°: the driver has to take it out (multiscan_driver's `imu.accelerometer.correct`). If `false`, or while there is no IMU data, the map is as tilted as the reflectors.
     - Default: `true`
   * `gravity_window_s` (Float) : **How many seconds of acceleration are averaged for that.** The robot may move and turn meanwhile; quiet moments count more.
     - Default: `5.0`
   * `imu_timeout_s` (Float) : **Without an IMU sample for this long, the map is leveled by the reflectors instead, with a warning.** Whenever that changes, a new average is started, and the previous transform stays until it has settled
     - Default: `0.5`
   * `max_boards_lean` (Float) : **Detections whose reflectors lean by more than this are ignored, with a warning (rad).** The lean of each detection is published on `metrics/fiducial/boards_lean`.
     - Default: `0.26`

* `traversibility` : **Traversibility analysis configuration**
   * `chunk_horizontal_range` (Float) : **Horizontal range for traversibility analysis**
     - Default: `3.5`
   * `chunk_vertical_range` (Float) : **Vertical range for traversibility analysis**
     - Default: `1.0`

---
### Tag Detection Node
_Config block:_ `tag_detection`

* `image_transport` (String) : **Transport type for image stream**
   - Default: `"raw"`

* `num_streams` (Integer) : **Number of camera streams that will be used - determines how many stream configurations are subsequently checked (below)**
   - Default: `1`

* `stream0` (String Array) : **String configurations for the first stream. First element is the image topic, second is the camera info topic, last is the frame id of the camera (Subsequent streams configured by incrementing the index)**
   - Default: `["/arena/cam1/image", "/arena/cam1/camera_info", "map"]`

* `stream0_offset` (Float Array) : **The camera's pose within the previously provided frame id - if not provided an identity pose will be used (Subsequent streams configured by incrementing the index)**
   - Default: `[0., 0., 0., 1., 0., 0., 0.]`

* `feature` : **General feature configuration**
   * `publish_best_detection_tf` (Integer) : **Transform publishing behavior**
      | Option | Description |
      |-|-|
      | `1`    | Publish best detection transforms |
      | `0`    | Don't publish |
      | `-1`   | Publish best detection transform only when filtering succeeded |
     - Default: `0`
   * `export_best_detection` (Integer) : **Detection publishing behavior**
      | Option | Description |
      |-|-|
      | `1`    | Publish best detection |
      | `0`    | Don't publish |
      | `-1`   | Publish best detection only when filtering succeeded |
     - Default: `-1`
   * `debug`
     * `export_all_detections` (Boolean) : **Export all detections for debugging**
       - Default: `true`
     * `publish_stream` (Boolean) : **Enable publishing output stream with annotations**
       - Default: `true`
     * `publish_individual_tag_solution_tfs` (Boolean) : **Enable publishing of individual tag solution transforms**
       - Default: `false`
     * `publish_group_solution_tfs` (Boolean) : **Enable publishing of group solution transforms**
       - Default: `true`

* `filtering` : **Filtering configuration**
   * `bounds_min` (Float Array) : **Minimum valid bound for tag detection (in world frame)**
     - Default: `[0.2, 0.2, -0.3]`
   * `bounds_max` (Float Array) : **Maximum valid bound for tag detection (in world frame)**
     - Default: `[6.68, 5., 0.3]`
   * `use_bounds` (Boolean) : **Enable/disable the use of bounds for tag detection**
     - Default: `true`
   * `thresh`
     * `min_tags_per_range` (Float) : **Minimum number of tags required per [avg] meter of distance to detected tags**
       - Default: `0.0` (disabled)
     * `max_rms_per_tag` (Float) : **Maximum valid RMS error per tag**
       - Default: `0.40`
     * `min_sum_pix_area` (Float) : **Minimum total pixel area required for detected tags**
       - Default: `5000.0`
     * `require_nonplanar_after` (Float) : **Distance beyond which nonplanar tags (2 or more required) are required**
       - Default: `1.5`

* `aruco` : **Definition of which tags to detect**
   * `predefined_family_idx` (Integer) : **ID code for tag family to detect (20 = AprilTag 36h11)**
     - Default: `20`
   * `tag_ids` (Float Array) : **IDs of the tags to detect**
     - Default: `[0., 1., 2., 3., 4., 5.]`

   * `tag0_static` (Boolean) : **Determines if the tag is treated as part of a mobile body or statically attached to the environment (Subsequent tag parameters defined by incrementing the index)**
     - Default: `false`
   * `tag0_frames` (String Array) : **The primary and root frame ids for which the tag is definted within. The first element is the frame id that the tag is immediately within, and the second is an optional frame id which can be used to group tags that are statically linked (TF2 transforms must be available between these frames for this to work) -- (Subsequent tag parameters defined by incrementing the index)**
     - Default: `["base_link"]` (no root frame provided)
   * `tag0_corners` (Float Array) : **Tag corner coordinates (x, y, z) whose order must begin with the bottom right corner and traverse in the clockwise direction! Non-coplanar points will cause errors. (Subsequent tag parameters defined by incrementing the index)**
     - Default: `[0.230, -0.354, 0.401, 0.038, -0.354, 0.397, 0.034, -0.354, 0.589, 0.226, -0.354, 0.593]`

   * `tag1_static` (Boolean)
     - Default: `false`
   * `tag1_frames` (String Array)
     - Default: `["base_link"]`
   * `tag1_corners` (Float Array)
     - Default: `[0.038, 0.354, 0.397, 0.230, 0.354, 0.401, 0.226, 0.354, 0.593, 0.034, 0.354, 0.589]`

   * `tag2_static` (Boolean)
     - Default: `false`
   * `tag2_frames` (String Array)
     - Default: `["base_link"]`
   * `tag2_corners` (Float Array)
     - Default: `[-0.003, -0.353, 0.338, -0.100, -0.281, 0.336, -0.102, -0.281, 0.456, -0.005, -0.353, 0.458]`

   * `tag3_static` (Boolean)
     - Default: `false`
   * `tag3_frames` (String Array)
     - Default: `["base_link"]`
   * `tag3_corners` (Float Array)
     - Default: `[-0.100, 0.281, 0.336, -0.003, 0.353, 0.338, -0.005, 0.353, 0.458, -0.102, 0.281, 0.456]`

   * `tag4_static` (Boolean)
     - Default: `false`
   * `tag4_frames` (String Array)
     - Default: `["base_link"]`
   * `tag4_corners` (Float Array)
     - Default: `[0.364, -0.280, 0.477, 0.303, -0.360, 0.476, 0.301, -0.360, 0.576, 0.362, -0.280, 0.577]`

   * `tag5_static` (Boolean)
     - Default: `false`
   * `tag5_frames` (String Array)
     - Default: `["base_link"]`
   * `tag5_corners` (Float Array)
     - Default: `[0.303, 0.360, 0.476, 0.364, 0.280, 0.477, 0.362, 0.280, 0.577, 0.301, 0.360, 0.576]`

__*Last updated on 1/19/26*__

__*Parameters relevant as of 2/19/25*__
