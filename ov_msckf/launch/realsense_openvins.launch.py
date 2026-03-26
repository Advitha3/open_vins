"""
Unified launch file: Intel RealSense D435I (with IMU) + OpenVINS MSCKF
----------------------------------------------------------------------
Starts:
  1. realsense2_camera node  - publishes /d435i/color/image_raw and /d435i/imu
  2. run_subscribe_msckf     - OpenVINS estimator using the realsense_d435i config
  3. rviz2 (optional)        - visualization

Usage examples:
  # Basic run
  ros2 launch ov_msckf realsense_openvins.launch.py

  # With RViz
  ros2 launch ov_msckf realsense_openvins.launch.py rviz_enable:=true
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

# ---------------------------------------------------------------------------
# Launch arguments
# ---------------------------------------------------------------------------
launch_args = [
    # --- OpenVINS args ---
    DeclareLaunchArgument(
        name="ov_enable",
        default_value="true",
        description="Enable OpenVINS node",
    ),
    DeclareLaunchArgument(
        name="rviz_enable",
        default_value="false",
        description="Enable RViz2 visualizer",
    ),
    DeclareLaunchArgument(
        name="verbosity",
        default_value="INFO",
        description="OpenVINS log level: ALL, DEBUG, INFO, WARNING, ERROR, SILENT",
    ),
    DeclareLaunchArgument(
        name="use_stereo",
        default_value="false",
        description="Use stereo constraints (requires two cameras)",
    ),
    DeclareLaunchArgument(
        name="max_cameras",
        default_value="1",
        description="Number of cameras: 1 = mono (color), 2 = stereo",
    ),
    DeclareLaunchArgument(
        name="save_total_state",
        default_value="false",
        description="Save full state + calibration to file",
    ),
    # --- RealSense driver args ---
    DeclareLaunchArgument(
        name="serial_no",
        default_value="''",
        description="RealSense serial number (empty = auto-detect)",
    ),
    DeclareLaunchArgument(
        name="color_width",
        default_value="640",
        description="Color stream width (must match calibration: 640 for D435I)",
    ),
    DeclareLaunchArgument(
        name="color_height",
        default_value="480",
        description="Color stream height (must match calibration)",
    ),
    DeclareLaunchArgument(
        name="color_fps",
        default_value="30",
        description="Color stream framerate",
    ),
    DeclareLaunchArgument(
        name="gyro_fps",
        default_value="200",
        description="Gyroscope update rate (Hz) – D435I BMI055 default: 200 (max 400)",
    ),
    DeclareLaunchArgument(
        name="accel_fps",
        default_value="63",
        description="Accelerometer update rate (Hz)",
    ),
    DeclareLaunchArgument(
        name="use_sim_time",
        default_value="false",
        description="Use simulation clock (false for real hardware)",
    ),
    DeclareLaunchArgument(
        name="log_excel",
        default_value="false",
        description="Log position, covariance, and twist to CSV/Excel format",
    ),
]


# ---------------------------------------------------------------------------
# Launch setup
# ---------------------------------------------------------------------------
def launch_setup(context):
    # Resolve paths
    ov_share = get_package_share_directory("ov_msckf")
    config_path = os.path.join(ov_share, "config", "realsense_d435i", "estimator_config.yaml")

    if not os.path.isfile(config_path):
        return [
            LogInfo(
                msg="ERROR: realsense_d435i estimator_config.yaml not found at: {}".format(
                    config_path
                )
            )
        ]

    # Path to the excel logger script
    # We first try to find it in the share directory (if installed)
    # otherwise we look in the source directory
    excel_logger_path = os.path.join(ov_share, "scripts", "odom_to_excel.py")
    if not os.path.exists(excel_logger_path):
        # Fallback to absolute source path if not installed
        excel_logger_path = "/home/bhavit/open_vins/src/open_vins/ov_msckf/scripts/odom_to_excel.py"

    # ------------------------------------------------------------------
    # Node 1: RealSense2 Camera driver
    #   camera_name      = "d435i"  → topics: /d435i/color/image_raw, /d435i/imu
    #   camera_namespace = ""       → NO extra namespace prefix
    #   NOTE: do NOT set a ROS2 node namespace here – camera_name already
    #         creates the /d435i/ prefix. Adding both would double it.
    #   unite_imu_method = 2        → merges gyro + accel into /d435i/imu
    # ------------------------------------------------------------------
    realsense_node = Node(
        package="realsense2_camera",
        executable="realsense2_camera_node",
        name="d435i",
        output="screen",
        parameters=[
            {
                # Camera identity
                "camera_name": "d435i",
                "camera_namespace": "",
                "serial_no": LaunchConfiguration("serial_no"),
                # -- Color stream (640x480 @ 30fps matches D435I calibration) --
                "enable_color": True,
                "rgb_camera.color_profile": "{},{},15".format(
                    LaunchConfiguration("color_width").perform(context),
                    LaunchConfiguration("color_height").perform(context),
                ),
                # -- Depth (Enabled for Obstacle Detection) --
                "enable_depth": True,
                "depth_module.profile": "640,480,15",
                "enable_infra1": False,
                "enable_infra2": False,
                # -- IMU --
                "enable_gyro": True,
                "enable_accel": True,
                "gyro_fps": int(LaunchConfiguration("gyro_fps").perform(context)),
                "accel_fps": int(LaunchConfiguration("accel_fps").perform(context)),
                # Merge gyro + accel → /d435i/imu  (2 = linear interpolation)
                "unite_imu_method": 2,
                # Misc
                "publish_tf": True,
                "enable_sync": True,
                "align_depth.enable": True,
                "initial_reset": True,
                "base_frame_id": "camera_link", # Force the base frame to camera_link
            }
        ],
    )

    # ------------------------------------------------------------------
    # Node 1.5: Depth to LaserScan (for Nav2)
    # ------------------------------------------------------------------
    depth_to_scan_node = Node(
        package="depthimage_to_laserscan",
        executable="depthimage_to_laserscan_node",
        name="depthimage_to_laserscan",
        parameters=[{
            "output_frame": "camera_link",
            "range_min": 0.1,
            "range_max": 5.0,
            "scan_height": 10,
        }],
        remappings=[
            ("camera_info", "/camera/d435i/color/camera_info"), # Aligned depth
            ("image", "/camera/d435i/aligned_depth_to_color/image_raw"),
            ("scan", "/scan"),
        ],
    )

    # ------------------------------------------------------------------
    # Node 2: OpenVINS MSCKF estimator
    # ------------------------------------------------------------------
    openvins_node = Node(
        package="ov_msckf",
        executable="run_subscribe_msckf",
        name="run_subscribe_msckf",
        namespace="ov_msckf",
        condition=IfCondition(LaunchConfiguration("ov_enable")),
        output="screen",
        parameters=[
            {
                "verbosity": LaunchConfiguration("verbosity"),
                "use_stereo": LaunchConfiguration("use_stereo"),
                "max_cameras": LaunchConfiguration("max_cameras"),
                "save_total_state": LaunchConfiguration("save_total_state"),
                "config_path": config_path,
                "use_sim_time": LaunchConfiguration("use_sim_time"),
                "publish_tf": True,
                "world_frame": "odom",
                "body_frame": "camera_link",
            }
        ],
    )

    # ------------------------------------------------------------------
    # Node 2.5: RViz2 (optional)
    # ------------------------------------------------------------------
    rviz_cfg = os.path.join(ov_share, "launch", "display_ros2.rviz")
    rviz_node = Node(
        package="rviz2",
        executable="rviz2",
        condition=IfCondition(LaunchConfiguration("rviz_enable")),
        arguments=["-d", rviz_cfg, "--ros-args", "--log-level", "warn"],
        output="screen",
    )

    # ------------------------------------------------------------------
    # Node 3: Navigation 2 (Nav2)
    # ------------------------------------------------------------------
    nav2_params = os.path.join(ov_share, "config", "realsense_d435i", "nav2_params.yaml")
    nav2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(get_package_share_directory("nav2_bringup"), "launch", "navigation_launch.py")
        ),
        launch_arguments={
            "use_sim_time": "false",
            "params_file": nav2_params,
        }.items(),
    )

    # ------------------------------------------------------------------
    # Node 3: Excel Logger (optional)
    # ------------------------------------------------------------------
    excel_logger_node = Node(
        package="ov_msckf",
        executable=excel_logger_path,
        name="odom_excel_logger",
        condition=IfCondition(LaunchConfiguration("log_excel")),
        output="screen",
        parameters=[{
            "output_dir": os.path.join(os.getcwd(), "logs"),
            "file_prefix": "vins_trajectory"
        }]
    )

    # Static transform: map -> odom (identity for now)
    static_tf_node = Node(
        package="tf2_ros",
        executable="static_transform_publisher",
        name="map_to_odom",
        arguments=["0", "0", "0", "0", "0", "0", "map", "odom"],
    )

    return [realsense_node, depth_to_scan_node, openvins_node, rviz_node, nav2_launch, static_tf_node, excel_logger_node]


# ---------------------------------------------------------------------------
# Entry point
# ---------------------------------------------------------------------------
def generate_launch_description():
    opfunc = OpaqueFunction(function=launch_setup)
    ld = LaunchDescription(launch_args)
    ld.add_action(opfunc)
    return ld
