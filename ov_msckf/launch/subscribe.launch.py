from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from ament_index_python.packages import get_package_share_directory
import math
import os


def _is_true(value):
    return str(value).strip().lower() in ("true", "1", "yes", "on")


launch_args = [
    # Estimator configuration
    DeclareLaunchArgument(
        "config",
        default_value="euroc_mav",
        description="configuration directory containing estimator_config.yaml",
    ),
    DeclareLaunchArgument(
        "config_path",
        default_value="",
        description="explicit estimator_config.yaml; otherwise use config",
    ),

    # Node namespace, logging, and RViz
    DeclareLaunchArgument("namespace", default_value="ov_msckf"),
    DeclareLaunchArgument("ov_enable", default_value="true", description="enable OpenVINS node"),
    DeclareLaunchArgument(
        "verbosity",
        default_value="INFO",
        description="ALL, DEBUG, INFO, WARNING, ERROR, SILENT",
    ),
    DeclareLaunchArgument("rviz", default_value="false", description="start RViz"),
    DeclareLaunchArgument("rviz_enable", default_value="false", description="alias for rviz"),

    # Camera setup
    DeclareLaunchArgument("max_cameras", default_value="2"),
    DeclareLaunchArgument("use_stereo", default_value="true"),

    DeclareLaunchArgument("use_sim_time", default_value="false"),
    DeclareLaunchArgument("live_clock_guard", default_value="true", description="Check live stamps against wall time. Disable for external bag playback."),
    # Dataset and ROS 2 bag playback
    DeclareLaunchArgument("dataset", default_value="V1_01_easy"),
    DeclareLaunchArgument(
        "dobag",
        default_value="false",
        description="play the ROS 2 bag; false subscribes to live topics",
    ),
    DeclareLaunchArgument(
        "bag",
        default_value="",
        description="bag directory; empty uses ~/datasets/euroc/<dataset>_db",
    ),
    DeclareLaunchArgument(
        "bag_start",
        default_value="0",
        description="skip this many seconds from the beginning of the bag",
    ),
    DeclareLaunchArgument("bag_rate", default_value="1", description="positive playback rate"),
    DeclareLaunchArgument(
        "bag_topics",
        default_value="/imu0 /cam0/image_raw /cam1/image_raw",
        description="space-separated topics to play from the bag; empty plays all topics",
    ),

    # Estimated trajectory and timing output
    DeclareLaunchArgument("dosave", default_value="false", description="start ov_eval/pose_to_file"),
    DeclareLaunchArgument("path_est", default_value="/tmp/traj_estimate.txt"),
    DeclareLaunchArgument("dotime", default_value="false", description="record estimator timing"),
    DeclareLaunchArgument("path_time", default_value="/tmp/traj_timing.txt"),

    # Groundtruth trajectory alignment and display
    DeclareLaunchArgument("dolivetraj", default_value="false", description="start ov_eval/live_align_trajectory"),
    DeclareLaunchArgument(
        "alignment_type",
        default_value="posyaw",
        choices=["posyaw", "posyawsingle", "se3", "se3single", "sim3", "none"],
    ),
    DeclareLaunchArgument(
        "path_gt",
        default_value="",
        description="GT CSV or TXT; empty finds EuRoC ASL GT beside the bag",
    ),

    # Full estimator state output
    DeclareLaunchArgument("save_total_state", default_value="false"),
]


def launch_setup(context):
    value = lambda key: LaunchConfiguration(key).perform(context)
    bag = value("bag") or os.path.join(os.path.expanduser("~/datasets/euroc"), value("dataset") + "_db")
    dobag = _is_true(value("dobag"))
    dolivetraj = _is_true(value("dolivetraj"))
    rviz_enabled = _is_true(value("rviz")) or _is_true(value("rviz_enable"))
    bag_start, bag_rate = float(value("bag_start")), float(value("bag_rate"))

    if not math.isfinite(bag_start) or bag_start < 0 or not math.isfinite(bag_rate) or bag_rate <= 0:
        raise RuntimeError("bag_start must be finite and nonnegative; bag_rate must be finite and positive")
    if dobag and not os.path.isfile(os.path.join(bag, "metadata.yaml")):
        raise RuntimeError("ROS 2 bag metadata does not exist: " + bag)

    share_dir = get_package_share_directory("ov_msckf")
    config = value("config") or "euroc_mav"
    config_path = value("config_path") or os.path.join(share_dir, "config", config, "estimator_config.yaml")
    if not os.path.isfile(config_path):
        raise RuntimeError("Estimator config does not exist: " + config_path)

    path_gt = value("path_gt")
    if dolivetraj:
        if not path_gt and config.startswith("euroc_"):
            sequence = os.path.basename(os.path.normpath(bag))
            if sequence.endswith("_db"):
                sequence = sequence[:-3]
            path_gt = os.path.join(
                os.path.dirname(bag),
                "ASL",
                sequence,
                "mav0",
                "state_groundtruth_estimate0",
                "data.csv",
            )
        if not path_gt or not os.path.isfile(path_gt):
            raise RuntimeError("dolivetraj requires a valid groundtruth CSV or TXT: " + path_gt)

    namespace = value("namespace")
    topic_root = "/" + namespace.strip("/") if namespace.strip("/") else ""
    parameter = lambda key, kind: ParameterValue(LaunchConfiguration(key), value_type=kind)

    actions = []

    estimator = Node(
        package="ov_msckf",
        executable="run_subscribe_msckf",
        namespace=namespace,
        condition=IfCondition(LaunchConfiguration("ov_enable")),
        output="screen",
        parameters=[{
            "config_path": config_path,
            "use_sim_time": parameter("use_sim_time", bool),
            "live_clock_guard": not dobag and _is_true(value("live_clock_guard")),
            "verbosity": parameter("verbosity", str),
            "use_stereo": parameter("use_stereo", bool),
            "max_cameras": parameter("max_cameras", int),
            "record_timing_information": parameter("dotime", bool),
            "record_timing_filepath": parameter("path_time", str),
            "save_total_state": parameter("save_total_state", bool),
        }],
    )
    actions.append(estimator)

    recorder = Node(
        package="ov_eval",
        executable="pose_to_file",
        name="recorder_estimate",
        namespace=namespace,
        condition=IfCondition(LaunchConfiguration("dosave")),
        output="screen",
        parameters=[{
            "topic": topic_root + "/poseimu",
            "topic_type": "PoseWithCovarianceStamped",
            "output": parameter("path_est", str),
        }],
    )
    actions.append(recorder)

    aligner = Node(
        package="ov_eval",
        executable="live_align_trajectory",
        name="live_align_trajectory",
        namespace=namespace,
        condition=IfCondition(LaunchConfiguration("dolivetraj")),
        output="log",
        parameters=[{
            "alignment_type": parameter("alignment_type", str),
            "path_gt": path_gt,
        }],
        remappings=[
            ("/ov_msckf/pathimu", topic_root + "/pathimu"),
            ("/ov_msckf/pathgt", topic_root + "/pathgt"),
        ],
    )
    actions.append(aligner)

    if rviz_enabled:
        rviz_topics = [
            "pathimu",
            "pathgt",
            "poseimu",
            "odomimu",
            "trackhist",
            "points_msckf",
            "points_slam",
            "points_aruco",
            "points_sim",
            "loop_depth_colored",
            "loop_feats",
        ]
        actions.append(
            Node(
                package="rviz2",
                executable="rviz2",
                arguments=[
                    "-d",
                    os.path.join(share_dir, "launch", "display_ros2.rviz"),
                    "--ros-args",
                    "--log-level",
                    "warn",
                ],
                remappings=[("/ov_msckf/" + topic, topic_root + "/" + topic) for topic in rviz_topics],
            )
        )

    if dobag:
        bag_cmd = [
            "ros2", "bag", "play", bag,
            "--start-offset", str(bag_start),
            "--rate", str(bag_rate),
            "--disable-keyboard-controls",
        ]
        if _is_true(value("use_sim_time")):
            bag_cmd.append("--clock")
        bag_topics = value("bag_topics").split()
        if bag_topics:
            bag_cmd.extend(["--topics", *bag_topics])
        actions.append(
            TimerAction(
                period=3.0,
                actions=[ExecuteProcess(cmd=bag_cmd, output="screen")],
            )
        )

    return actions


def generate_launch_description():
    return LaunchDescription(launch_args + [OpaqueFunction(function=launch_setup)])
