from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "model_names",
                default_value="['cube_1','cube_2','cube_3']",
                description="List of Gazebo model names to update, in PoseArray order.",
            ),
            DeclareLaunchArgument(
                "reference_frame",
                default_value="world",
                description="Reference frame used when updating entity poses.",
            ),
            DeclareLaunchArgument(
                "use_pose_array",
                default_value="true",
                description="Subscribe to PoseArray topic for batch updates.",
            ),
            DeclareLaunchArgument(
                "pose_array_topic",
                default_value="/digital_twin/object_poses",
                description="PoseArray topic providing object poses.",
            ),
            DeclareLaunchArgument(
                "entity_state_topic",
                default_value="/digital_twin/entity_state",
                description="EntityState topic providing per-object updates.",
            ),
            Node(
                package="pick_place_exercise",
                executable="digital_twin_sync",
                name="digital_twin_sync",
                output="screen",
                parameters=[
                    {
                        "model_names": LaunchConfiguration("model_names"),
                        "reference_frame": LaunchConfiguration("reference_frame"),
                        "use_pose_array": LaunchConfiguration("use_pose_array"),
                        "pose_array_topic": LaunchConfiguration("pose_array_topic"),
                        "entity_state_topic": LaunchConfiguration("entity_state_topic"),
                    }
                ],
            ),
        ]
    )
