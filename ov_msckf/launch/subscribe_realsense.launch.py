"""Start the local D435i driver (optional) and OpenVINS with the RealSense configuration.

Default D435i hardware profile (tuned for VIO + optional RGB dataset recording):
- Infra1 + Infra2 (Y8 / mono8): 848x480 @ 30 Hz, IR dot emitter OFF, Depth OFF
- Stereo exposure: auto-exposure ON with hard upper cap <= 8-10 ms (default 8000 us)
- Mono RGB (RGB8): optional (default OFF for VIO; use record_flight.launch.py or enable_color:=true), 848x480 @ 30/15 Hz,
  auto_exposure_priority OFF (never drops FPS for exposure)
- IMU: Gyro 200 Hz + Accel 200 Hz, unite_imu_method=2 (linear interpolation)
- global_time_enabled: ON across Stereo, RGB, and Motion modules

Launching ``realsense2_camera_node`` directly ensures hardware parameters not listed in
upstream ``rs_launch.py`` (such as ``depth_module.emitter_enabled``,
``depth_module.auto_exposure_limit*``, and ``*.global_time_enabled``) are applied cleanly.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _is_true(value):
    return str(value).strip().lower() in ("true", "1", "yes", "on")


def _clean_serial(raw):
    text = str(raw).strip()
    if len(text) >= 2 and text[0] == text[-1] and text[0] in ("'", "\""):
        return text[1:-1].strip()
    return text


def _camera_driver_running():
    my_pid = os.getpid()
    for entry in os.listdir("/proc"):
        if not entry.isdigit() or int(entry) == my_pid:
            continue
        try:
            with open(f"/proc/{entry}/cmdline", "rb") as f:
                args = [a.decode("utf-8", errors="ignore") for a in f.read().split(b"\x00") if a]
        except OSError:
            continue
        if any(os.path.basename(arg) == "realsense2_camera_node" for arg in args):
            return True
    return False


launch_args = [
    DeclareLaunchArgument("config", default_value="realsense", description="OpenVINS config directory."),
    DeclareLaunchArgument("config_path", default_value="", description="Explicit estimator_config.yaml path."),
    DeclareLaunchArgument("use_sim_time", default_value="false"),
    DeclareLaunchArgument("live_clock_guard", default_value="true"),
    DeclareLaunchArgument("initial_reset", default_value="true", description="Reset the D435i only when starting a new driver."),
    DeclareLaunchArgument("start_camera", default_value="true", description="Start realsense2_camera_node."),
    DeclareLaunchArgument(
        "serial_no",
        default_value="",
        description="Optional D435i serial number (empty uses the first detected camera).",
    ),
    DeclareLaunchArgument("enable_color", default_value="false", description="Enable mono RGB stream (off by default for VIO)."),
    DeclareLaunchArgument("color_fps", default_value="30", description="RGB FPS (30 or 15 if frames drop)."),
    DeclareLaunchArgument(
        "infra_exposure_limit_us",
        default_value="8000",
        description="Stereo IR auto-exposure upper limit in microseconds (<= 8000-10000 us).",
    ),
    DeclareLaunchArgument("gyro_fps", default_value="200", description="Gyroscope FPS."),
    DeclareLaunchArgument("accel_fps", default_value="200", description="Accelerometer FPS."),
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

    if _is_true(value("start_camera")) and _camera_driver_running():
        actions.append(
            LogInfo(msg="[subscribe_realsense] Detected running realsense2_camera_node -> reusing it (skipping duplicate driver).")
        )
    elif _is_true(value("start_camera")):
        enable_color = _is_true(value("enable_color"))
        color_fps = int(value("color_fps"))
        if color_fps not in (15, 30):
            raise RuntimeError(
                f"Unsupported color_fps={color_fps}. Only 30 or 15 Hz is allowed for 848x480 RGB."
            )
        exposure_limit_us = int(value("infra_exposure_limit_us"))
        gyro_fps = int(value("gyro_fps"))
        accel_fps = int(value("accel_fps"))

        cam_params = {
            "initial_reset": _is_true(value("initial_reset")),
            "serial_no": _clean_serial(value("serial_no")),
            "enable_depth": False,
            "enable_infra1": True,
            "enable_infra2": True,
            "depth_module.infra_profile": "848x480x30",
            "depth_module.infra1_format": "Y8",
            "depth_module.infra2_format": "Y8",
            "depth_module.emitter_enabled": 0,
            "depth_module.enable_auto_exposure": True,
            "depth_module.auto_exposure_limit_toggle": True,
            "depth_module.auto_exposure_limit": exposure_limit_us,
            "depth_module.global_time_enabled": True,
            "enable_color": enable_color,
            "rgb_camera.color_profile": f"848x480x{color_fps}",
            "rgb_camera.color_format": "RGB8",
            "rgb_camera.enable_auto_exposure": True,
            "rgb_camera.auto_exposure_priority": False,
            "rgb_camera.global_time_enabled": True,
            "enable_gyro": True,
            "enable_accel": True,
            "gyro_fps": gyro_fps,
            "accel_fps": accel_fps,
            "unite_imu_method": 2,
            "motion_module.global_time_enabled": True,
        }

        # Prefer JetPack RSUSB librealsense2 when installed so D435i IMU works without kernel HID patches.
        rsusb_lib = os.environ.get("RSUSB_LIB_DIR", "/home/jetson/px4_openvins_exp/rsusb_install/lib")
        additional_env = {}
        if os.path.isdir(rsusb_lib):
            existing_ld = os.environ.get("LD_LIBRARY_PATH", "")
            parts = [p for p in existing_ld.split(":") if p and p != rsusb_lib]
            additional_env["LD_LIBRARY_PATH"] = ":".join([rsusb_lib] + parts)

        actions.append(
            Node(
                package="realsense2_camera",
                executable="realsense2_camera_node",
                namespace="/",
                name="camera",
                output="screen",
                parameters=[cam_params],
                additional_env=additional_env,
                emulate_tty=True,
            )
        )

    ov_include = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            os.path.join(ov_msckf_share, "launch", "subscribe.launch.py")
        ),
        launch_arguments={
            "config": value("config"),
            "use_sim_time": value("use_sim_time"),
            "live_clock_guard": value("live_clock_guard"),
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
    actions.append(ov_include)
    return actions


def generate_launch_description():
    return LaunchDescription(launch_args + [OpaqueFunction(function=launch_setup)])
