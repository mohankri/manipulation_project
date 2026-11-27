from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

def generate_launch_description():
    return LaunchDescription([
  
         # Object detection node
        Node(
            package='object_detection',
            executable='static_transform',  # Uses the entry point
            name='static_transform', 
            #parameters=[
            #    {'camera_topic': '/camera/image_raw'},
            #    {'model': 'yolov8n-pose.pt'},
            #],
            output='screen'
        ),

        # Object detection node
        Node(
            package='object_detection',
            executable='object_detection',  # Uses the entry point
            name='object_detection', 
            #parameters=[
            #    {'camera_topic': '/camera/image_raw'},
            #    {'model': 'yolov8n-pose.pt'},
            #],
            output='screen'
        ),
    ])