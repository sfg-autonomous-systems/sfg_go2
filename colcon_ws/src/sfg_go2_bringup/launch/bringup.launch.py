import launch
import sfg_utils.launch_utils
from launch.actions import IncludeLaunchDescription, SetLaunchConfiguration
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import PathJoinSubstitution
from launch_ros.actions import ComposableNodeContainer
from launch_ros.substitutions import FindPackageShare
from nav2_common.launch import RewrittenYaml
from rospkg import get_package_name
from sfg_utils.fqn import (
    Component,
    Resource,
    RosFqnBuilder,
    RosFqnSegment,
    Scope,
)

package_name = get_package_name(__file__)
local_namespace = RosFqnBuilder().scope(Scope.Local).agent()
global_namespace = RosFqnBuilder().scope(Scope.Global).agent()


def generate_launch_description() -> launch.LaunchDescription:
    agent_launch_description_entities = (
        sfg_utils.launch_utils.get_launch_description_entities(
            "sfg_agent",
            "agent.launch.py",
        )
    )

    hardware_interface_launch_description_entities = (
        sfg_utils.launch_utils.get_launch_description_entities(
            "sfg_go2_hardware_interface",
            "hardware_interface.launch.py",
        )
    )

    navigation_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            PathJoinSubstitution(
                [
                    FindPackageShare("sfg_nav2"),
                    "launch",
                    "nav2.launch.py",
                ]
            )
        ),
        launch_arguments=[
            (
                "param_file",
                RewrittenYaml(
                    source_file=PathJoinSubstitution(
                        [
                            FindPackageShare(package_name),
                            "config",
                            "nav2_params.yaml",
                        ]
                    ),
                    root_key=local_namespace.build(
                        RosFqnSegment.Scope, RosFqnSegment.Agent
                    ),
                    param_rewrites={
                        "behavior_server.ros__parameters.robot_base_frame": local_namespace.resource(
                            Resource.Custom, "base_link"
                        ).build(RosFqnSegment.Agent, RosFqnSegment.Resource),
                        "behavior_server.ros__parameters.local_frame": local_namespace.resource(
                            Resource.Custom, "odom"
                        ).build(RosFqnSegment.Agent, RosFqnSegment.Resource),
                        "bt_navigator.ros__parameters.robot_base_frame": local_namespace.resource(
                            Resource.Custom, "base_link"
                        ).build(RosFqnSegment.Agent, RosFqnSegment.Resource),
                        "bt_navigator.ros__parameters.odom_topic": local_namespace.component(
                            Component.LocomotionController
                        )
                        .resource(Resource.Odom)
                        .build(),
                        "controller_server.ros__parameters.odom_topic": local_namespace.component(
                            Component.LocomotionController
                        )
                        .resource(Resource.Odom)
                        .build(),
                        "collision_monitor.ros__parameters.pointcloud.topic": global_namespace.component(
                            Component.Lidar, "back"
                        )
                        .resource(Resource.PointCloud)
                        .build(),
                        "collision_monitor.ros__parameters.base_frame_id": local_namespace.resource(
                            Resource.Custom, "base_link"
                        ).build(RosFqnSegment.Agent, RosFqnSegment.Resource),
                        "collision_monitor.ros__parameters.odom_frame_id": local_namespace.resource(
                            Resource.Custom, "odom"
                        ).build(RosFqnSegment.Agent, RosFqnSegment.Resource),
                        "collision_monitor.ros__parameters.cmd_vel_out_topic": global_namespace.component(
                            Component.LocomotionController
                        )
                        .resource(Resource.CmdVel)
                        .build(),
                        "local_costmap.local_costmap.ros__parameters.global_frame": local_namespace.resource(
                            Resource.Custom, "odom"
                        ).build(RosFqnSegment.Agent, RosFqnSegment.Resource),
                        "local_costmap.local_costmap.ros__parameters.robot_base_frame": local_namespace.resource(
                            Resource.Custom, "base_link"
                        ).build(RosFqnSegment.Agent, RosFqnSegment.Resource),
                        "local_costmap.local_costmap.ros__parameters.obstacle_layer.lidar.topic": global_namespace.component(
                            Component.Lidar, "back"
                        )
                        .resource(Resource.PointCloud)
                        .build(),
                        "local_costmap.local_costmap.ros__parameters.obstacle_layer.lidar_clearing.topic": global_namespace.component(
                            Component.Lidar, "back"
                        )
                        .resource(Resource.PointCloud)
                        .build(),
                        "global_costmap.global_costmap.ros__parameters.robot_base_frame": local_namespace.resource(
                            Resource.Custom, "base_link"
                        ).build(RosFqnSegment.Agent, RosFqnSegment.Resource),
                        "global_costmap.global_costmap.ros__parameters.obstacle_layer.lidar.topic": global_namespace.component(
                            Component.Lidar, "back"
                        )
                        .resource(Resource.PointCloud)
                        .build(),
                        "global_costmap.global_costmap.ros__parameters.obstacle_layer.lidar_clearing.topic": global_namespace.component(
                            Component.Lidar, "back"
                        )
                        .resource(Resource.PointCloud)
                        .build(),
                        "smoother_server.ros__parameters.odom_topic": local_namespace.component(
                            Component.LocomotionController
                        )
                        .resource(Resource.Odom)
                        .build(),
                        "velocity_smoother.ros__parameters.odom_topic": local_namespace.component(
                            Component.LocomotionController
                        )
                        .resource(Resource.Odom)
                        .build(),
                    },
                    convert_types=True,
                ),
            ),
        ],
    )

    return launch.LaunchDescription(
        [
            SetLaunchConfiguration(
                "metadata_filepath",
                PathJoinSubstitution(
                    [FindPackageShare(package_name), "config", "agent_metadata.yaml"]
                ),
            ),
            *agent_launch_description_entities.launch_arguments,
            *hardware_interface_launch_description_entities.launch_arguments,
            *agent_launch_description_entities.nodes,
            *hardware_interface_launch_description_entities.nodes,
            navigation_launch,
            ComposableNodeContainer(
                package="rclcpp_components",
                executable="component_container_mt",
                namespace=local_namespace.build(
                    RosFqnSegment.Scope, RosFqnSegment.Agent
                ),
                name="bringup_container",
                output="screen",
                composable_node_descriptions=[
                    *agent_launch_description_entities.composable_nodes,
                    *hardware_interface_launch_description_entities.composable_nodes,
                ],
            ),
        ]
    )
