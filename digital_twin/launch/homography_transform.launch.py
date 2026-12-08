from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription(
        [
            DeclareLaunchArgument(
                "image_points",
                default_value="[]",
                description="Four image corner points as flat list [u0,v0,u1,v1,u2,v2,u3,v3].",
            ),
            DeclareLaunchArgument(
                "table_points",
                default_value="[]",
                description="Four table-plane points as flat list [x0,y0,x1,y1,x2,y2,x3,y3] in meters.",
            ),
            DeclareLaunchArgument(
                "table_height",
                default_value="0.75",
                description="Table top height (meters) in world frame.",
            ),
            DeclareLaunchArgument(
                "object_z_offset",
                default_value="0.025",
                description="Object center offset above table (meters).",
            ),
            DeclareLaunchArgument(
                "input_topic",
                default_value="/digital_twin/pixel_poses",
                description="PoseArray with pixel coordinates in position.x/y.",
            ),
            DeclareLaunchArgument(
                "output_topic",
                default_value="/digital_twin/object_poses",
                description="PoseArray with world coordinates for sync node.",
            ),
            DeclareLaunchArgument(
                "output_frame_id",
                default_value="world",
                description="Frame ID for published PoseArray.",
            ),
            Node(
                package="pick_place_exercise",
                executable="homography_transform",
                name="homography_transform",
                output="screen",
                parameters=[
                    {
                        "image_points": LaunchConfiguration("image_points"),
                        "table_points": LaunchConfiguration("table_points"),
                        "table_height": LaunchConfiguration("table_height"),
                        "object_z_offset": LaunchConfiguration("object_z_offset"),
                        "input_topic": LaunchConfiguration("input_topic"),
                        "output_topic": LaunchConfiguration("output_topic"),
                        "output_frame_id": LaunchConfiguration("output_frame_id"),
                    }
                ],
            ),
        ]
    )
