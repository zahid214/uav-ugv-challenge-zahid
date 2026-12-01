from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration as LC
from launch_ros.actions import Node


def generate_launch_description():
    args = [
        DeclareLaunchArgument("hover_alt", default_value="5.0"),
        DeclareLaunchArgument("tolerance", default_value="2.0"),
        DeclareLaunchArgument("csv_path", default_value="tracking_log.csv"),
        DeclareLaunchArgument("ugv_pose_topic", default_value="/ugv/pose"),
        DeclareLaunchArgument("ugv_frame", default_value="enu"),
        DeclareLaunchArgument("sim_ugv", default_value="true"),
    ]
    tracker = Node(package="uav_tracker", executable="tracker_node", output="screen",
                   parameters=[{"hover_alt": LC("hover_alt"), "tolerance": LC("tolerance"),
                                "csv_path": LC("csv_path"), "ugv_pose_topic": LC("ugv_pose_topic"),
                                "ugv_frame": LC("ugv_frame")}])
    ugv = Node(package="uav_tracker", executable="ugv_sim_node", output="screen",
               condition=IfCondition(LC("sim_ugv")))
    return LaunchDescription(args + [tracker, ugv])
