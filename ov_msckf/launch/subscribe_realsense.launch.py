"""Start the local D435i driver (optional) and OpenVINS with the RealSense configuration.

The RealSense configuration in ``config/realsense`` subscribes to
``/camera/infra1/image_rect_raw``, ``/camera/infra2/image_rect_raw``, and
``/camera/imu``. The camera driver therefore runs in the root namespace with
the node name ``camera``; using its package default namespace would instead
publish ``/camera/camera/...`` topics.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def _is_true(value):
    return str(value).strip().lower() in ("true", "1", "yes", "on")


def _format_realsense_serial(raw):
    text = str(raw).strip()
    if len(text) >= 2 and text[0] == text[-1] and text[0] in ("'", "\""):
        inner = text[1:-1].strip()
    else:
        inner = text
    # realsense2_camera expects a quoted string so numeric serials are not parsed as ints.
    return f"'{inner}'"


launch_args = [
    DeclareLaunchArgument("config", default_value="realsense", description="OpenVINS config directory."),
    DeclareLaunchArgument("config_path", default_value="", description="Explicit estimator_config.yaml path."),
    DeclareLaunchArgument("start_camera", default_value="true", description="Start realsense2_camera driver."),
    DeclareLaunchArgument(
        "serial_no",
        default_value="",
        description="Optional D435i serial number (empty uses the first detected camera).",
    ),
    DeclareLaunchArgument("namespace", default_value="ov_msckf", description="OpenVINS namespace."),
    DeclareLaunchArgument("verbosity", default_value="INFO", description="OpenVINS print verbosity."),
    DeclareLaunchArgument("use_stereo", default_value="true", description="Enable stereo tracking."),
    DeclareLaunchArgument("max_cameras", default_value="2", description="Number of cameras."),
    DeclareLaunchArgument("rviz", default_value="false", description="Start RViz."),
    DeclareLaunchArgument("rviz_enable", default_value="false", description="Alias for rviz."),
    DeclareLaunchArgument("dosave", default_value="false", description="Start ov_eval/pose_to_file."),
    DeclareLaunchArgument("path_est", default_value="/tmp/traj_estimate.txt", description="Trajectory output path."),
    DeclareLaunchArgument("dotime", default_value="false", description="Record estimator timing."),
    DeclareLaunchArgument("path_time", default_value="/tmp/traj_timing.txt", description="Timing output path."),
    DeclareLaunchArgument("save_total_state", default_value="false", description="Save full estimator state."),
]


def launch_setup(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    ov_msckf_share = get_package_share_directory("ov_msckf")
    actions = []

    if _is_true(value("start_camera")):
        realsense_share = get_package_share_directory("realsense2_camera")
        actions.append(
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(realsense_share, "launch", "rs_launch.py")
                ),
                launch_arguments={
                    "serial_no": _format_realsense_serial(value("serial_no")),
                    "camera_namespace": "/",
                    "camera_name": "camera",
                    "enable_color": "false",
                    "enable_depth": "false",
                    "enable_infra1": "true",
                    "enable_infra2": "true",
                    "depth_module.infra_profile": "848x480x30",
                    # Keep IR cameras for VIO, but disable the depth IR laser/speckle emitter.
                    "depth_module.emitter_enabled": "0",
                    "enable_gyro": "true",
                    "enable_accel": "true",
                    "gyro_fps": "200",
                    "accel_fps": "200",
                    "unite_imu_method": "2",
                }.items(),
            )
        )

    actions.append(
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(
                os.path.join(ov_msckf_share, "launch", "subscribe.launch.py")
            ),
            launch_arguments={
                "config": value("config"),
                "config_path": value("config_path"),
                "namespace": value("namespace"),
                "verbosity": value("verbosity"),
                "use_stereo": value("use_stereo"),
                "max_cameras": value("max_cameras"),
                "rviz": value("rviz"),
                "rviz_enable": value("rviz_enable"),
                "dosave": value("dosave"),
                "path_est": value("path_est"),
                "dotime": value("dotime"),
                "path_time": value("path_time"),
                "save_total_state": value("save_total_state"),
            }.items(),
        )
    )
    return actions


def generate_launch_description():
    return LaunchDescription(launch_args + [OpaqueFunction(function=launch_setup)])
