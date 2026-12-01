# Copyright 2025 Lihan Chen
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import os
import json
import math
import yaml

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (
    DeclareLaunchArgument,
    GroupAction,
    IncludeLaunchDescription,
    SetEnvironmentVariable,
    OpaqueFunction,
    SetLaunchConfiguration,
)
from launch.conditions import (
    IfCondition,
    LaunchConfigurationEquals,
    LaunchConfigurationNotEquals,
)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import Node, PushRosNamespace, SetRemap
from launch_ros.descriptions import ParameterFile
from nav2_common.launch import ReplaceString, RewrittenYaml


def validate_passage_map_reference(passage_path, map_path):
    """离线地图防错：图片坐标原点不能冒充 map 世界坐标。

    仅检查文件明确携带的参考元数据；无参考的旧语义文件保持兼容。
    在线 SLAM 不调用此检查，扩图/移动栅格原点不会改变通道世界坐标。
    """
    with open(passage_path, encoding="utf-8") as stream:
        passage = json.load(stream)
    reference = passage.get("map_reference", passage.get("map"))
    if not reference:
        return
    with open(map_path, encoding="utf-8") as stream:
        map_info = yaml.safe_load(stream)
    origin = map_info["origin"]
    ref_origin = reference["origin"]
    ref_yaw = reference.get("yaw", ref_origin[2] if len(ref_origin) > 2 else 0.0)
    same = all(math.isclose(float(a), float(b), abs_tol=1e-6, rel_tol=0.) for a, b in [
        (reference["resolution"], map_info["resolution"]),
        (ref_origin[0], origin[0]), (ref_origin[1], origin[1]),
    ]) and abs(math.remainder(float(ref_yaw) - float(origin[2]), 2 * math.pi)) < 1e-6
    if not same:
        raise RuntimeError(
            f"Passage/map reference mismatch: {passage_path} has origin={ref_origin}, "
            f"yaw={ref_yaw}, resolution={reference['resolution']}; "
            f"{map_path} has origin={origin}, resolution={map_info['resolution']}. "
            "Import the actual map YAML into the editor and re-export passages. "
            "Changing JSON origin alone does not transform existing endpoints/regions."
        )


def resolve_passage_file(context):
    """离线地图可自动读取同名通道；建图时默认无通道，不依赖旧地图。"""
    path = LaunchConfiguration("passage_file").perform(context)
    mapping = LaunchConfiguration("slam").perform(context).lower() == "true"
    map_path = LaunchConfiguration("map").perform(context)
    if path == "auto":
        sidecar = os.path.splitext(os.path.abspath(map_path))[0] + ".passages.json"
        path = sidecar if not mapping and os.path.isfile(sidecar) else ""
    if path and not os.path.isfile(path):
        raise RuntimeError("Passage file does not exist: " + path)
    if path and not mapping:
        validate_passage_map_reference(path, map_path)
    return [SetLaunchConfiguration("passage_file", os.path.abspath(path) if path else "")]


def generate_launch_description():
    # Get the launch directory
    bringup_dir = get_package_share_directory("pb2025_nav_bringup")
    launch_dir = os.path.join(bringup_dir, "launch")

    # Create the launch configuration variables
    namespace = LaunchConfiguration("namespace")
    slam = LaunchConfiguration("slam")
    passage_file = LaunchConfiguration("passage_file", default="")
    map_yaml_file = LaunchConfiguration("map")
    prior_pcd_file = LaunchConfiguration("prior_pcd_file")
    use_sim_time = LaunchConfiguration("use_sim_time")
    params_file = LaunchConfiguration("params_file")
    autostart = LaunchConfiguration("autostart")
    use_composition = LaunchConfiguration("use_composition")
    use_respawn = LaunchConfiguration("use_respawn")
    log_level = LaunchConfiguration("log_level")
    continuous_relocalization = LaunchConfiguration("continuous_relocalization")
    relocalization_interval = LaunchConfiguration("relocalization_interval")
    max_iterations = LaunchConfiguration("max_iterations")

    # Create our own temporary YAML files that include substitutions
    param_substitutions = {"use_sim_time": use_sim_time, "yaml_filename": map_yaml_file}

    # Only it applies when `namespace` is not empty.
    # '<robot_namespace>' keyword shall be replaced by 'namespace' launch argument
    # in config file 'nav2_multirobot_params.yaml' as a default & example.
    # User defined config file should contain '<robot_namespace>' keyword for the replacements.
    params_file = ReplaceString(
        source_file=params_file,
        replacements={"<robot_namespace>": ("")},
        condition=LaunchConfigurationEquals("namespace", ""),
    )

    params_file = ReplaceString(
        source_file=params_file,
        replacements={"<robot_namespace>": ("/", namespace)},
        condition=LaunchConfigurationNotEquals("namespace", ""),
    )

    configured_params = ParameterFile(
        RewrittenYaml(
            source_file=params_file,
            root_key=namespace,
            param_rewrites=param_substitutions,
            convert_types=True,
        ),
        allow_substs=True,
    )

    stdout_linebuf_envvar = SetEnvironmentVariable(
        "RCUTILS_LOGGING_BUFFERED_STREAM", "1"
    )

    colorized_output_envvar = SetEnvironmentVariable("RCUTILS_COLORIZED_OUTPUT", "1")

    declare_namespace_cmd = DeclareLaunchArgument(
        "namespace", default_value="", description="Top-level namespace"
    )

    declare_slam_cmd = DeclareLaunchArgument(
        "slam", default_value="False", description="Whether run a SLAM"
    )

    declare_map_yaml_cmd = DeclareLaunchArgument(
        "map", description="Full path to map yaml file to load"
    )

    declare_prior_pcd_file_cmd = DeclareLaunchArgument(
        "prior_pcd_file", description="Full path to prior PCD file to load"
    )

    declare_use_sim_time_cmd = DeclareLaunchArgument(
        "use_sim_time",
        default_value="false",
        description="Use simulation (Gazebo) clock if true",
    )

    declare_params_file_cmd = DeclareLaunchArgument(
        "params_file",
        default_value=os.path.join(bringup_dir, "params", "nav2_params.yaml"),
        description="Full path to the ROS2 parameters file to use for all launched nodes",
    )

    declare_autostart_cmd = DeclareLaunchArgument(
        "autostart",
        default_value="true",
        description="Automatically startup the nav2 stack",
    )

    declare_use_composition_cmd = DeclareLaunchArgument(
        "use_composition",
        default_value="True",
        description="Whether to use composed bringup",
    )

    declare_use_respawn_cmd = DeclareLaunchArgument(
        "use_respawn",
        default_value="False",
        description="Whether to respawn if a node crashes. Applied when composition is disabled.",
    )

    declare_log_level_cmd = DeclareLaunchArgument(
        "log_level", default_value="info", description="log level"
    )

    # Specify the actions
    bringup_cmd_group = GroupAction(
        [
            PushRosNamespace(namespace=namespace),
            SetRemap("/tf", "tf"),
            SetRemap("/tf_static", "tf_static"),
            Node(
                condition=IfCondition(use_composition),
                name="nav2_container",
                package="rclcpp_components",
                executable="component_container_isolated",
                parameters=[configured_params, {"autostart": autostart}],
                arguments=["--ros-args", "--log-level", log_level],
                output="screen",
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(launch_dir, "slam_launch.py")
                ),
                condition=IfCondition(slam),
                launch_arguments={
                    "namespace": namespace,
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "use_respawn": use_respawn,
                    "params_file": params_file,
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(launch_dir, "localization_launch.py")
                ),
                condition=IfCondition(PythonExpression(["not ", slam])),
                launch_arguments={
                    "namespace": namespace,
                    "map": map_yaml_file,
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "params_file": params_file,
                    "prior_pcd_file": prior_pcd_file,
                    "use_composition": use_composition,
                    "use_respawn": use_respawn,
                    "container_name": "nav2_container",
                    "passage_file": passage_file,
                    "continuous_relocalization": continuous_relocalization,
                    "relocalization_interval": relocalization_interval,
                    "max_iterations": max_iterations,
                }.items(),
            ),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(
                    os.path.join(launch_dir, "navigation_launch.py")
                ),
                launch_arguments={
                    "namespace": namespace,
                    "use_sim_time": use_sim_time,
                    "autostart": autostart,
                    "params_file": params_file,
                    "use_composition": use_composition,
                    "use_respawn": use_respawn,
                    "container_name": "nav2_container",
                    "passage_file": passage_file,
                    "simulate_deformation": LaunchConfiguration("simulate_deformation"),
                }.items(),
            ),
        ]
    )

    # Create the launch description and populate
    ld = LaunchDescription()

    # Set environment variables
    ld.add_action(stdout_linebuf_envvar)
    ld.add_action(colorized_output_envvar)

    # Declare the launch options
    ld.add_action(declare_namespace_cmd)
    ld.add_action(DeclareLaunchArgument("passage_file", default_value="auto", description="Editor channel JSON"))
    ld.add_action(DeclareLaunchArgument("simulate_deformation", default_value="false", description="Simulation only: mock mechanism feedback"))
    ld.add_action(declare_slam_cmd)
    ld.add_action(declare_map_yaml_cmd)
    ld.add_action(declare_prior_pcd_file_cmd)
    ld.add_action(declare_use_sim_time_cmd)
    ld.add_action(DeclareLaunchArgument(
        "continuous_relocalization", default_value="",
        description="true/false; empty: use params file",
    ))
    ld.add_action(DeclareLaunchArgument(
        "relocalization_interval", default_value="",
        description="Interval between relocalization attempts [s]; empty: use params file",
    ))
    ld.add_action(DeclareLaunchArgument(
        "max_iterations", default_value="",
        description="Maximum GICP iterations per relocalization attempt; empty: use params file",
    ))
    ld.add_action(declare_params_file_cmd)
    ld.add_action(declare_autostart_cmd)
    ld.add_action(declare_use_composition_cmd)
    ld.add_action(declare_use_respawn_cmd)
    ld.add_action(declare_log_level_cmd)

    # Add the actions to launch all of the navigation nodes
    ld.add_action(OpaqueFunction(function=resolve_passage_file))
    ld.add_action(bringup_cmd_group)

    return ld

