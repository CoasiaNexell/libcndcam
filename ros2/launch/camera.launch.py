# SPDX-License-Identifier: Apache-2.0
# Copyright (c) 2026 CoAsia Nexell Co., Ltd.
"""Single entry point for both camera types.

camera_type:=usb   -> usb_camera_node as a plain node (its executable). The
                       node is also registered as the component
                       cndcam_ros::UsbCameraNode, for a user's own container.
camera_type:=gmsl  -> a component container with the two GMSL Composable
                       Nodes from DESIGN.md §2.2: gmsl_capture_isp_node
                       (Node 1, owns the camera) and stereo_depth_node
                       (Node 2, rectify + depth, opens no camera).

Every node goes into the namespace camera_name and publishes under
namespace-relative names, so a USB and a GMSL camera answer on the same
topics (/camera/left/image_rect, /camera/depth/image_rect_raw, ...). Node 2
subscribes to left/image_raw and right/image_raw in that same namespace, so
the two GMSL nodes connect with no remapping. camera_name is also passed to
every node as its frame_id prefix ("<camera_name>_left_optical_frame", ...);
no TF is published.

The GMSL container is the single-threaded component_container: the rate is
bound by Node 2's work per frame, so more threads do not help (DESIGN.md §4).

use_ipc sets use_intra_process_comms on both GMSL Composable Nodes. It only
matters between nodes in the same container: a subscriber in another process
(rviz2, ros2 topic hz) still gets its own copy.

Each branch loads config/common.yaml first, then the type-specific file
(config/usb.yaml or config/gmsl.yaml), which wins on any overlapping key,
then params_file if one is given; the parameters set from launch arguments
come last. The config files are read from the installed share directory, so
an edit to the source tree's config/ reaches a launch only after the package
is built and installed again; params_file needs no rebuild.

width, height and fps are applied only when given: left empty, they do not
override the YAML files, whose 0 means the device or model default.
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, OpaqueFunction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration, PythonExpression
from launch_ros.actions import ComposableNodeContainer, Node
from launch_ros.descriptions import ComposableNode
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    camera_type_arg = DeclareLaunchArgument(
        "camera_type",
        default_value="usb",
        description='"usb" (CND, one node) or "gmsl" (CNS, two Composable Nodes)',
    )
    camera_name_arg = DeclareLaunchArgument(
        "camera_name",
        default_value="camera",
        description="Namespace of every topic (/<camera_name>/...) and frame_id prefix "
                    "(<camera_name>_left_optical_frame, <camera_name>_right_optical_frame)",
    )
    model_dir_arg = DeclareLaunchArgument(
        "model_dir",
        default_value="",
        description="GMSL: folder holding the NSDNet engines (nsdnet_*.engine), "
                    "e.g. a libcndcam checkout's resource/models",
    )
    use_ipc_arg = DeclareLaunchArgument(
        "use_ipc",
        default_value="true",
        description="GMSL: use_intra_process_comms for the two Composable Nodes in the "
                    "container",
    )

    gpu_rectify_arg = DeclareLaunchArgument(
        "gpu_rectify",
        default_value="true",
        description="GMSL: rectify on the GPU and hand the pair to the depth engine in "
                    "device memory (stereo_depth_node gpu_rectify); false = CPU rectify",
    )

    engine_table_arg = DeclareLaunchArgument(
        "engine_table",
        default_value=os.path.join(get_package_share_directory("cndcam_ros"), "config", "nsdnet_engines.yaml"),
        description="GMSL: NSDNet engine table (baseline groups and rectified sizes -> engine "
                    "files in model_dir); read only when model_path is not set",
    )

    left_serial_arg = DeclareLaunchArgument(
        "left_serial",
        default_value="",
        description="GMSL: left eye, as a /dev/video index (\"101\") or path; empty = the "
                    "module default (left /dev/video101)",
    )
    right_serial_arg = DeclareLaunchArgument(
        "right_serial",
        default_value="",
        description="GMSL: right eye, same form; empty = the module default (/dev/video100). "
                    "Set both or neither, to two different devices",
    )

    params_file_arg = DeclareLaunchArgument(
        "params_file",
        default_value="",
        description="A parameter YAML applied after common.yaml and usb.yaml/gmsl.yaml, "
                    "e.g. a copy with width/height/fps changed; no rebuild needed",
    )
    capture_args = [
        DeclareLaunchArgument(
            name,
            default_value="",
            description=f"Capture {name}; empty = keep the YAML value (0 = device/model default)",
        )
        for name in ("width", "height", "fps")
    ]

    camera_type = LaunchConfiguration("camera_type")
    camera_name = LaunchConfiguration("camera_name")
    ipc_args = [{"use_intra_process_comms": LaunchConfiguration("use_ipc")}]

    pkg_share = get_package_share_directory("cndcam_ros")
    common_yaml = os.path.join(pkg_share, "config", "common.yaml")
    usb_yaml = os.path.join(pkg_share, "config", "usb.yaml")
    gmsl_yaml = os.path.join(pkg_share, "config", "gmsl.yaml")
    name_param = {"camera_name": camera_name}

    def make_nodes(context):
        # Launch-time values: an empty argument must add no parameter at all,
        # or its default would override what the YAML files set.
        extra_params = []
        params_file = LaunchConfiguration("params_file").perform(context)
        if params_file:
            extra_params.append(params_file)
        overrides = {}
        for name in ("width", "height", "fps"):
            value = LaunchConfiguration(name).perform(context).strip()
            if value:
                try:
                    overrides[name] = int(value)
                except ValueError:
                    raise RuntimeError(f"{name}:={value} is not an integer")
        if overrides:
            extra_params.append(overrides)

        is_usb = IfCondition(PythonExpression(["'", camera_type, "' == 'usb'"]))
        is_gmsl = IfCondition(PythonExpression(["'", camera_type, "' == 'gmsl'"]))

        usb_node = Node(
            package="cndcam_ros",
            executable="usb_camera_node",
            name="usb_camera_node",
            namespace=camera_name,
            output="screen",
            parameters=[common_yaml, usb_yaml, *extra_params, name_param],
            condition=is_usb,
        )

        gmsl_container = ComposableNodeContainer(
            name="cndcam_gmsl_container",
            namespace=camera_name,
            package="rclcpp_components",
            executable="component_container",
            output="screen",
            composable_node_descriptions=[
                ComposableNode(
                    package="cndcam_ros",
                    plugin="cndcam_ros::GmslCaptureIspNode",
                    name="gmsl_capture_isp_node",
                    namespace=camera_name,
                    # value_type=str: launch would otherwise read "101" as an
                    # integer, which the node's string parameter rejects.
                    parameters=[common_yaml, gmsl_yaml, *extra_params, name_param,
                                {"left_serial": ParameterValue(LaunchConfiguration("left_serial"), value_type=str),
                                 "right_serial": ParameterValue(LaunchConfiguration("right_serial"), value_type=str)}],
                    extra_arguments=ipc_args,
                ),
                ComposableNode(
                    package="cndcam_ros",
                    plugin="cndcam_ros::StereoDepthNode",
                    name="stereo_depth_node",
                    namespace=camera_name,
                    # value_type=bool: the parameter is declared bool, so a string
                    # such as "false" must not reach it.
                    parameters=[common_yaml, gmsl_yaml, *extra_params, name_param,
                                {"model_dir": LaunchConfiguration("model_dir"),
                                 "engine_table": LaunchConfiguration("engine_table"),
                                 "gpu_rectify": ParameterValue(LaunchConfiguration("gpu_rectify"), value_type=bool)}],
                    extra_arguments=ipc_args,
                ),
            ],
            condition=is_gmsl,
        )

        return [usb_node, gmsl_container]

    return LaunchDescription([
        camera_type_arg,
        camera_name_arg,
        model_dir_arg,
        engine_table_arg,
        use_ipc_arg,
        gpu_rectify_arg,
        left_serial_arg,
        right_serial_arg,
        params_file_arg,
        *capture_args,
        OpaqueFunction(function=make_nodes),
    ])
