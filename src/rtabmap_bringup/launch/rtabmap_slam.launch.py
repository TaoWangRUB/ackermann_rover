#!/usr/bin/env python3
"""Launch RTAB-Map SLAM for the Ackermann rover."""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue

EMPTY_PARAMS_FILE = os.path.join(
    get_package_share_directory('rtabmap_bringup'), 'config', 'empty_overrides.yaml'
)
JETSON_PROFILE_FILE = os.path.join(
    get_package_share_directory('rtabmap_bringup'), 'config', 'jetson_profile.yaml'
)

# DB lives under the workspace mount so it persists across container restarts.
# Host equivalent: <repo>/.rtabmap/rover.db (repo is mounted at /workspace).
RTABMAP_DB_PATH = '/workspace/.rtabmap/rover.db'

ARGUMENTS = [
    DeclareLaunchArgument(
        'use_sim_time',
        default_value='true',
        description='Use simulation (Gazebo) clock if true.'
    ),
    DeclareLaunchArgument(
        'localization',
        default_value='false',
        choices=['true', 'false'],
        description='Run RTAB-Map in localization-only mode.'
    ),
    DeclareLaunchArgument(
        'delete_db_on_start',
        default_value='false',
        choices=['true', 'false'],
        description='Wipe the RTAB-Map database at startup (mapping mode only; '
                    'forced off when localization:=true).'
    ),
    DeclareLaunchArgument(
        'vision',
        default_value='true',
        choices=['true', 'false'],
        description='Start depthimage_to_laserscan, which makes /scan from the depth image. '
                    'false = it is not started and /scan has to come from another node (a lidar). '
                    'Does not choose the odometry: that is one of the use_*_odom arguments.'
    ),
    DeclareLaunchArgument(
        'use_t265_odom',
        default_value='false',
        choices=['true', 'false'],
        description='Use T265 tracking camera as the odometry source for EKF '
                    'and RTAB-Map while keeping VO/ICP published on their own '
                    'topics for debugging or comparison.'
    ),
    DeclareLaunchArgument(
        'use_vins_odom',
        default_value='false',
        choices=['true', 'false'],
        description='Use VINS-Fusion as the odometry source for EKF and RTAB-Map '
                    'while keeping VO/ICP published on their own topics.'
    ),
    DeclareLaunchArgument(
        'use_cuvslam_odom',
        default_value='false',
        choices=['true', 'false'],
        description='Use cuVSLAM as the odometry source for EKF and RTAB-Map.'
    ),
    DeclareLaunchArgument(
        'use_rgbd_odom',
        default_value='false',
        choices=['true', 'false'],
        description='Use cuVSLAM RGBD as the odometry source for EKF and RTAB-Map.'
    ),
    DeclareLaunchArgument(
        't265_odom_topic',
        default_value='/t265/odom_base',
        description='T265 odometry topic (used when use_t265_odom:=true).'
    ),
    DeclareLaunchArgument(
        'vins_odom_topic',
        default_value='/vins_odom',
        description='VINS odometry topic (used when use_vins_odom:=true).'
    ),
    DeclareLaunchArgument(
        'cuvslam_odom_topic',
        default_value='/cuvslam_odom',
        description='cuVSLAM odometry topic (used when use_cuvslam_odom:=true).'
    ),
    DeclareLaunchArgument(
        'cuvslam_rgbd_odom_topic',
        default_value='/cuvslam_rgbd_odom',
        description='cuVSLAM RGBD odometry topic (used when use_rgbd_odom:=true).'
    ),
    DeclareLaunchArgument(
        'rtabmap_viz',
        default_value='true',
        choices=['true', 'false'],
        description='Launch rtabmap_viz for debugging.'
    ),
    DeclareLaunchArgument(
        'rtabmap_detection_rate',
        default_value='1.0',
        description='RTAB-Map signature creation rate in Hz. Use 0 to process every frame.'
    ),
    DeclareLaunchArgument(
        'rtabmap_vis_min_inliers',
        default_value='6',
        description='Minimum visual inliers required by RTAB-Map to accept loop closures. '
                    'RTAB-Map enforces an internal minimum of 6 — lower values are silently clamped. '
                    'Default 6 is the most permissive legal value; raise to 10-20 if false-positive '
                    'closures appear on a feature-rich scene.'
    ),
    DeclareLaunchArgument(
        'rtabmap_vis_max_features',
        default_value='1200',
        description='Maximum number of visual features extracted by RTAB-Map for loop closure.'
    ),
    DeclareLaunchArgument(
        'rtabmap_vis_estimation_type',
        default_value='1',
        description='RTAB-Map loop verification estimator: 0=3D-3D, 1=PnP (3D-2D, default, needs depth), 2=2D-2D epipolar (no depth required).'
    ),
    DeclareLaunchArgument(
        'rtabmap_vis_max_depth',
        default_value='4.0',
        description='Max depth [m] for features used in loop verification. '
                    'D435i depth becomes unreliable beyond ~4-5m (noise >5% relative); '
                    'clip features at 4m so PnP/3D-3D verification only uses well-conditioned '
                    'keypoints. Set 0 to disable the limit.'
    ),
    DeclareLaunchArgument(
        'rtabmap_kp_detector_strategy',
        default_value='6',
        description='RTAB-Map BoW feature detector: 0=SURF, 2=ORB, 6=GFTT/BRIEF (default), 8=GFTT/BRISK, 9=KAZE.'
    ),
    DeclareLaunchArgument(
        'rtabmap_vis_epipolar_var',
        default_value='0.02',
        description='Max epipolar geometry variance for accepting a 2D-2D loop closure (Vis/EstimationType=2). Default 0.02; raise to 0.3-0.5 for rotation-dominant motion.'
    ),
    DeclareLaunchArgument(
        'rtabmap_reg_strategy',
        default_value='2',
        description='Registration strategy for loop verification: 0=Vis only, 1=ICP only, '
                    '2=Vis+ICP cascade (default — needs /scan, which subscribe_scan=True now '
                    'guarantees by consuming depthimage_to_laserscan output when vision=true).'
    ),
    DeclareLaunchArgument(
        'rtabmap_linear_update',
        default_value='0.2',
        description='Min linear motion (m) before adding a new node. Smaller = denser map but tiny baseline between '
                    'adjacent nodes -> epipolar/PnP verification fails on near-zero translation. Default 0.2m '
                    'guarantees enough parallax for visual loop verification. RTAB-Map default is 0.1m.'
    ),
    DeclareLaunchArgument(
        'rtabmap_angular_update',
        default_value='0.2',
        description='Min angular motion (rad) before adding a new node. Default 0.2 (≈11.5°) filters '
                    'small angular jitter — important for hand-held cameras and noisy IMU integration. '
                    'RTAB-Map default is 0.1.'
    ),
    DeclareLaunchArgument(
        'approx_sync_max_interval',
        default_value='0.1',
        description='Maximum interval allowed by the RGB-D approximate synchronizers.'
    ),
    # Read by nothing in this file; declared because robot_bringup.launch.py and
    # scripts/start_rosbag_session.sh set it.
    DeclareLaunchArgument(
        'imu_raw_topic', default_value='/l515/imu/raw',
        description='imu topic from sensor'),
    
    DeclareLaunchArgument(
        'rgb_image_topic', default_value='/l515/image',
        description='imu topic from sensor'),
    
    DeclareLaunchArgument(
        'rgb_camera_info_topic', default_value='/l515/camera_info',
        description='imu topic from sensor'),
    
    DeclareLaunchArgument(
        'depth_image_topic', default_value='/l515/depth_image',
        description='imu topic from sensor'),
    
    DeclareLaunchArgument(
        'depth_camera_info_topic', default_value='/l515/camera_info',
        description='imu topic from sensor'),

    # /scan's own depth input. RTAB-Map needs the depth aligned to the colour image (one pixel
    # grid for features and depth); depthimage_to_laserscan needs only a depth image and its own
    # camera_info. On the rover the aligned depth carries the colour frame's time and stalls with
    # the colour stream (2026-12-17: 25-46 % of aligned depth images carried a stale colour
    # stamp, up to 23 s old), so robot_bringup gives the scan the camera's own depth image.
    DeclareLaunchArgument(
        'scan_depth_image_topic', default_value='',
        description='Depth image depthimage_to_laserscan makes /scan from. Empty = '
                    'depth_image_topic (the one RTAB-Map gets).'),

    DeclareLaunchArgument(
        'scan_depth_camera_info_topic', default_value='',
        description='camera_info of scan_depth_image_topic. Empty = depth_camera_info_topic.'),

    DeclareLaunchArgument(
        'scan_frame', default_value='ackermann/base_link',
        description='frame_id of /scan (depthimage_to_laserscan output_frame). That node takes the '
                    'ranges in the depth camera\'s horizontal image plane and only writes this name '
                    'into the message, so it must be the level body frame of the camera that took '
                    'the depth image: origin at the camera, x forward (e.g. d435i_depth_frame for '
                    'the camera\'s own depth image, d435i_color_frame for depth aligned to colour). '
                    'robot_bringup derives it from depth_camera. The default ackermann/base_link is '
                    'the old labelling (every scan point drawn as if the camera sat at base_link) '
                    'and stays only for callers that do not pass it.'),

    DeclareLaunchArgument(
        'rtabmap_udebug', default_value='false',
        choices=['true', 'false'],
        description='Pass --udebug to the rtabmap binary so its internal UDEBUG '
                    'logs appear (matcher counts, RANSAC inliers, etc.). Verbose; '
                    'use for diagnostic runs only.'),

    DeclareLaunchArgument(
        'jetson_profile', default_value='false',
        choices=['true', 'false'],
        description='Apply the Jetson-Xavier constrained-CPU profile '
                    '(config/jetson_profile.yaml): half the per-frame feature '
                    'pool, 1Hz detection rate, larger node-update threshold, '
                    'depth-image post-decimation. ~3x lower verifier latency '
                    'at the cost of ~3-4x fewer closures. Auto-applied by '
                    'start_jetson_session.sh.'),

    DeclareLaunchArgument(
        'marker_params_file', default_value=EMPTY_PARAMS_FILE,
        description='RTAB-Map marker detection settings generated from a course '
                    '(robot_bringup course:=...; see course_map). The default is the '
                    'empty stub: no marker detection, no parameter changes. Merged '
                    'before extra_rtabmap_params_file, so per-run overrides still win.'),
    DeclareLaunchArgument(
        'extra_rtabmap_params_file', default_value=EMPTY_PARAMS_FILE,
        description='Optional path to a YAML file with extra RTAB-Map parameters '
                    '(merged after the in-launch defaults; later wins). Use this for '
                    'tuning knobs that the launch file does not expose explicitly, '
                    'e.g. Vis/CorNNType, RGBD/LoopClosureReextractFeatures. The default '
                    'is an empty stub so the file path is always valid.'),
]


def _require_odometry_source(context):
    """End the launch when no odometry source is chosen: RTAB-Map would wait for it for ever."""
    sources = ('use_cuvslam_odom', 'use_rgbd_odom', 'use_vins_odom', 'use_t265_odom')
    if not any(LaunchConfiguration(s).perform(context) == 'true' for s in sources):
        raise RuntimeError('rtabmap: no odometry source is chosen and RTAB-Map starts none of '
                           f'its own: set one of {", ".join(sources)} to true')


def generate_launch_description() -> LaunchDescription:
    use_sim_time = LaunchConfiguration('use_sim_time')
    localization = LaunchConfiguration('localization')
    vision = LaunchConfiguration('vision')
    rtabmap_viz = LaunchConfiguration('rtabmap_viz')
    use_vins_odom = LaunchConfiguration('use_vins_odom')
    use_cuvslam_odom = LaunchConfiguration('use_cuvslam_odom')
    use_rgbd_odom = LaunchConfiguration('use_rgbd_odom')
    rtabmap_detection_rate = LaunchConfiguration('rtabmap_detection_rate')
    rtabmap_vis_min_inliers = LaunchConfiguration('rtabmap_vis_min_inliers')
    rtabmap_vis_max_features = LaunchConfiguration('rtabmap_vis_max_features')
    rtabmap_vis_estimation_type = LaunchConfiguration('rtabmap_vis_estimation_type')
    rtabmap_vis_max_depth = LaunchConfiguration('rtabmap_vis_max_depth')
    rtabmap_kp_detector_strategy = LaunchConfiguration('rtabmap_kp_detector_strategy')
    rtabmap_vis_epipolar_var = LaunchConfiguration('rtabmap_vis_epipolar_var')
    rtabmap_reg_strategy = LaunchConfiguration('rtabmap_reg_strategy')
    rtabmap_linear_update = LaunchConfiguration('rtabmap_linear_update')
    rtabmap_angular_update = LaunchConfiguration('rtabmap_angular_update')
    approx_sync_max_interval = LaunchConfiguration('approx_sync_max_interval')
    t265_odom_topic = LaunchConfiguration('t265_odom_topic')
    vins_odom_topic = LaunchConfiguration('vins_odom_topic')
    cuvslam_odom_topic = LaunchConfiguration('cuvslam_odom_topic')
    cuvslam_rgbd_odom_topic = LaunchConfiguration('cuvslam_rgbd_odom_topic')

    # Priority: cuVSLAM > cuVSLAM RGBD > VINS-Fusion > T265 built-in. This launch file starts no
    # odometry node; _require_odometry_source ends the launch when none of the four is chosen.
    odom_topic = PythonExpression([
        '"', cuvslam_odom_topic, '" if "', use_cuvslam_odom, '" == "true"'
        ' else ("', cuvslam_rgbd_odom_topic, '" if "', use_rgbd_odom, '" == "true"'
        ' else ("', vins_odom_topic, '" if "', use_vins_odom, '" == "true"'
        ' else "', t265_odom_topic, '"))'
    ])

    # Subscribe to /scan whether the source is a real lidar (vision=false) or
    # depthimage_to_laserscan (vision=true) — having the scan available lets
    # Reg/Strategy=2 (Vis+ICP cascade) actually have ICP data, instead of
    # silently nulling valid Vis transforms when ICP cannot find correspondences.
    subscribe_scan = True
    scan_topic = '/scan'

    rtabmap_parameters = {
        'subscribe_rgbd':True,
        'subscribe_scan':subscribe_scan,
        'subscribe_odom':True,
        'use_action_for_goal':True,
        'odom_sensor_sync': False,
        'database_path': RTABMAP_DB_PATH,
        # RTAB-Map's parameters should be strings:
        'Mem/NotLinkedNodesKept':'false',
        'Mem/RehearsalSimilarity': '0.3',
        'Grid/MaxGroundHeight': '0.1',
        'Grid/MaxObstacleHeight': '0.8',
        'Grid/NormalsSegmentation': 'false',
        'Grid/3D': 'false',
        'Grid/RayTracing': 'true',
        # Pin Grid/Sensor to 1 (camera/cloud) so rtabmap_ros's CoreWrapper does
        # NOT auto-flip it to 0 (laser scan) when subscribe_scan=True. The
        # auto-flip would produce a flat-top triangle from /scan's perpendicular-Z
        # values; pinning to 1 keeps the camera/cloud sector geometry.
        # Grid/RangeMax's auto-override is itself gated on Grid/Sensor==0, so it
        # keeps its default 5.0 m once Grid/Sensor=1 is pinned — no need to set
        # it explicitly. See CoreWrapper.cpp:459-479 and ADR-009.
        'Grid/Sensor': '1',
        'Reg/Force3DoF': 'true',
        'Kp/MaxFeatures': '1500',
        'Vis/CorGuessWinSize': '40',
        'RGBD/ProximityBySpace': 'true',
        'RGBD/ProximityMaxGraphDepth': '50',
        'RGBD/ProximityPathMaxNeighbors': '10',
        'RGBD/OptimizeFromGraphEnd': 'false',
        'approx_sync_max_interval': ParameterValue(
            approx_sync_max_interval, value_type=float
        ),
        'topic_queue_size': 30,
        'sync_queue_size': 30,
        'Rtabmap/DetectionRate': ParameterValue(rtabmap_detection_rate, value_type=str),
        'RGBD/LinearUpdate': ParameterValue(rtabmap_linear_update, value_type=str),
        'RGBD/AngularUpdate': ParameterValue(rtabmap_angular_update, value_type=str),
        'Vis/MinInliers': ParameterValue(rtabmap_vis_min_inliers, value_type=str),
        'Vis/MaxFeatures': ParameterValue(rtabmap_vis_max_features, value_type=str),
        'Vis/EstimationType': ParameterValue(rtabmap_vis_estimation_type, value_type=str),
        'Vis/MaxDepth': ParameterValue(rtabmap_vis_max_depth, value_type=str),
        'Kp/DetectorStrategy': ParameterValue(rtabmap_kp_detector_strategy, value_type=str),
        'Vis/EpipolarGeometryVar': ParameterValue(rtabmap_vis_epipolar_var, value_type=str),
    }

    shared_parameters = {
        'frame_id': 'ackermann/base_link',
        'use_sim_time': use_sim_time,
        'Reg/Strategy': ParameterValue(rtabmap_reg_strategy, value_type=str),
        'Reg/Force3DoF': 'true',
        'Mem/NotLinkedNodesKept': 'false',
        'Icp/PointToPlaneMinComplexity': '0.04'
    }

    sensor_remappings = [
        ('scan', scan_topic),
        ('imu', '/imu/data'),
        ('rgb/image', LaunchConfiguration('rgb_image_topic')), 
        ('rgb/camera_info', LaunchConfiguration('rgb_camera_info_topic')),
        ('depth/image', LaunchConfiguration('depth_image_topic')),
        ('depth/camera_info', LaunchConfiguration('depth_camera_info_topic')),
        ('cloud', '/camera/cloud')
    ]

    consumer_remappings = sensor_remappings + [
        ('odom', odom_topic),
    ]

    rgbd_sync = Node(
        package='rtabmap_sync',
        executable='rgbd_sync',
        output='screen',
        parameters=[{
            'approx_sync': True,
            'queue_size': 30,
            'approx_sync_max_interval': ParameterValue(
                approx_sync_max_interval, value_type=float
            ),
            'use_sim_time': use_sim_time
        }],
        remappings=sensor_remappings,
    )

    # Mapping mode splits into two conditional nodes so that -d is only passed
    # when the user explicitly asks for a wipe. Localization mode (handled below)
    # never gets -d: deleting the DB would erase the map being loaded.
    slam_mapping_keep = PythonExpression([
        '"true" if "', localization, '" == "false" and "',
        LaunchConfiguration('delete_db_on_start'), '" == "false" else "false"'
    ])
    slam_mapping_wipe = PythonExpression([
        '"true" if "', localization, '" == "false" and "',
        LaunchConfiguration('delete_db_on_start'), '" == "true" else "false"'
    ])

    extra_params_file = LaunchConfiguration('extra_rtabmap_params_file')
    marker_params_file = LaunchConfiguration('marker_params_file')

    # When jetson_profile=true, load jetson_profile.yaml; otherwise use the
    # empty stub. Both are valid file paths so launch_ros doesn't choke. Order
    # in slam_common_params puts user `extra_rtabmap_params_file` last, so
    # explicit per-run overrides still win over the Jetson defaults.
    jetson_profile_file = PythonExpression([
        "'", JETSON_PROFILE_FILE, "' if '",
        LaunchConfiguration('jetson_profile'), "' == 'true' else '",
        EMPTY_PARAMS_FILE, "'"
    ])

    slam_common_params = [rtabmap_parameters, shared_parameters,
                          {'Mem/IncrementalMemory': 'True'},
                          jetson_profile_file,
                          marker_params_file,
                          extra_params_file]

    # rtabmap binary's --udebug enables UDEBUG output via utilite. Each variant
    # below is gated by IfCondition so only one fires per run.
    udebug_on = PythonExpression([
        '"true" if "', LaunchConfiguration('rtabmap_udebug'), '" == "true" else "false"'
    ])
    udebug_off = PythonExpression([
        '"true" if "', LaunchConfiguration('rtabmap_udebug'), '" == "false" else "false"'
    ])

    slam_keep_quiet = Node(
        condition=IfCondition(PythonExpression([
            '"true" if "', slam_mapping_keep, '" == "true" and "', udebug_off, '" == "true" else "false"'
        ])),
        package='rtabmap_slam', executable='rtabmap', output='screen',
        parameters=slam_common_params, remappings=consumer_remappings,
    )
    slam_keep_debug = Node(
        condition=IfCondition(PythonExpression([
            '"true" if "', slam_mapping_keep, '" == "true" and "', udebug_on, '" == "true" else "false"'
        ])),
        package='rtabmap_slam', executable='rtabmap', output='screen',
        parameters=slam_common_params, remappings=consumer_remappings,
        arguments=['--udebug'],
    )
    slam_wipe_quiet = Node(
        condition=IfCondition(PythonExpression([
            '"true" if "', slam_mapping_wipe, '" == "true" and "', udebug_off, '" == "true" else "false"'
        ])),
        package='rtabmap_slam', executable='rtabmap', output='screen',
        parameters=slam_common_params, remappings=consumer_remappings,
        arguments=['-d'],
    )
    slam_wipe_debug = Node(
        condition=IfCondition(PythonExpression([
            '"true" if "', slam_mapping_wipe, '" == "true" and "', udebug_on, '" == "true" else "false"'
        ])),
        package='rtabmap_slam', executable='rtabmap', output='screen',
        parameters=slam_common_params, remappings=consumer_remappings,
        arguments=['-d', '--udebug'],
    )

    localization_node = Node(
        condition=IfCondition(localization),
        package='rtabmap_slam',
        executable='rtabmap',
        output='screen',
        parameters=[rtabmap_parameters, shared_parameters, {
            'Mem/IncrementalMemory': 'False',
            'Mem/InitWMWithAllNodes': 'True'
        }, jetson_profile_file, marker_params_file, extra_params_file],
        remappings=consumer_remappings,
    )

    rtabmap_viz_node = Node(
        condition=IfCondition(rtabmap_viz),
        package='rtabmap_viz',
        executable='rtabmap_viz',
        output='screen',
        parameters=[rtabmap_parameters, shared_parameters],
        remappings=consumer_remappings,
    )

    # output_frame is only a label: the ranges and angles are measured from the camera, so it
    # must be the camera's level body frame (scan_frame), not base_link. Labelled base_link, the
    # costmaps drew every point 0.20 m behind where the camera saw it, which on the half circles
    # pulled the marker plates outside the curve into the lane (false obstacle stops).
    depth_to_scan = Node(
        condition=IfCondition(vision),
        package='depthimage_to_laserscan',
        executable='depthimage_to_laserscan_node',
        name='rgbd_to_scan',
        parameters=[{
            'scan_height': 10,
            'range_min': 0.1,
            'range_max': 20.0,
            'output_frame': LaunchConfiguration('scan_frame'),
            'angle_min': -3.1415,
            'angle_max': 3.1415,
            'angle_increment': 0.0087,
            'use_sim_time': use_sim_time,
        }],
        remappings=[
            ('depth', PythonExpression([
                '"', LaunchConfiguration('scan_depth_image_topic'), '" or "',
                LaunchConfiguration('depth_image_topic'), '"'])),
            ('depth_camera_info', PythonExpression([
                '"', LaunchConfiguration('scan_depth_camera_info_topic'), '" or "',
                LaunchConfiguration('depth_camera_info_topic'), '"'])),
            ('scan', '/scan'),
        ],
    )
    
    # The depth camera's point cloud (/camera/cloud) and its floor/obstacle split run only with a
    # simulated clock (the simulator, bag replays). The simulation's speed and race Nav2 settings
    # mark obstacles from /camera/cloud (nav2_params_sim_speed.yaml, nav2_params_sim_race.yaml);
    # /camera/obstacles and /camera/ground have no reader anywhere. On the rover nothing reads
    # either node: Nav2 takes /scan and the blind-zone hold (nav2_params.yaml), RTAB-Map builds its
    # grid from the RGB-D images it gets itself (Grid/Sensor 1, no cloud subscription). There they
    # only took CPU from the board, whose saturation stalls the depth camera
    # (scripts/rover_units/in_container.sh); how much was not measured on the Xavier (on the Nano,
    # where depth is aligned at about 3/s, each stayed under 9 % of a core).
    # First, we need to convert depth image to a point cloud.
    rgbd_to_points = Node(
        package='rtabmap_util', executable='point_cloud_xyz', output='screen',
        condition=IfCondition(use_sim_time),
        parameters=[{'decimation': 2,
                     'max_depth': 20.0,
                     'voxel_size': 0.02,
                     'use_sim_time': use_sim_time}],
        remappings=sensor_remappings)
    
    # Second, we segment the floor from the obstacles.
    obstacle_parameters={
          'frame_id':'ackermann/base_link',
          'use_sim_time':use_sim_time,
          'subscribe_depth':True,
          'use_action_for_goal':True,
          'Reg/Force3DoF':'true',
          'Grid/RayTracing':'true', # Fill empty space
          'Grid/3D':'false', # Use 2D occupancy
          'Grid/RangeMax':'3',
          'Grid/NormalsSegmentation':'true', # Segment obstacles by surface normals
          'Grid/MaxGroundHeight':'0.1', # Points above 10 cm are obstacles
          'Grid/MaxObstacleHeight':'0.8',  # Points over 0.8 m are ignored
          'Optimizer/GravitySigma':'0' # Disable imu constraints (we are already in 2D)
    }
    obstacle_detection = Node(
        package='rtabmap_util', executable='obstacles_detection', output='screen',
        condition=IfCondition(use_sim_time),
        parameters=[obstacle_parameters],
        remappings=[('obstacles', '/camera/obstacles'),
                    ('ground', '/camera/ground')])
    
    os.makedirs(os.path.dirname(RTABMAP_DB_PATH), exist_ok=True)

    ld = LaunchDescription(ARGUMENTS)
    # First: launch leaves a process running that it started before an action raised.
    ld.add_action(OpaqueFunction(function=_require_odometry_source))
    ld.add_action(rgbd_sync)
    ld.add_action(depth_to_scan)
    ld.add_action(slam_keep_quiet)
    ld.add_action(slam_keep_debug)
    ld.add_action(slam_wipe_quiet)
    ld.add_action(slam_wipe_debug)
    ld.add_action(localization_node)
    ld.add_action(rgbd_to_points)
    ld.add_action(obstacle_detection)
    ld.add_action(rtabmap_viz_node)

    return ld
