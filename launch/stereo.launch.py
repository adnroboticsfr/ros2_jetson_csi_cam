from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('left_id',  default_value='0',   description='sensor-id caméra gauche'),
        DeclareLaunchArgument('right_id', default_value='1',   description='sensor-id caméra droite (-1 = mono)'),
        DeclareLaunchArgument('width',    default_value='640',  description='Largeur de sortie'),
        DeclareLaunchArgument('height',   default_value='480',  description='Hauteur de sortie'),
        DeclareLaunchArgument('fps',      default_value='15',   description='Fréquence de publication'),

        Node(
            package='jetson_csi_cam',
            executable='stereo_node',
            name='jetson_csi_cam',
            output='screen',
            parameters=[{
                'left_id':  LaunchConfiguration('left_id'),
                'right_id': LaunchConfiguration('right_id'),
                'width':    LaunchConfiguration('width'),
                'height':   LaunchConfiguration('height'),
                'fps':      LaunchConfiguration('fps'),
            }],
        ),
    ])
