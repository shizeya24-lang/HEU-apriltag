"""启动识别节点。source:=video 时一并启动回放节点，source:=live 时只起识别节点。"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue
from launch_ros.substitutions import FindPackageShare
from launch.substitutions import PathJoinSubstitution


def launch_setup(context):
    source = LaunchConfiguration('source').perform(context)
    board_yaml = LaunchConfiguration('board_yaml').perform(context)
    if not board_yaml:
        raise RuntimeError('Set board_yaml to config/board.yaml')

    actions = []

    if source == 'video':
        video_path = LaunchConfiguration('video_path').perform(context)
        if not video_path:
            raise RuntimeError('source:=video 时必须给 video_path')
        actions.append(IncludeLaunchDescription(
            PythonLaunchDescriptionSource([
                PathJoinSubstitution([FindPackageShare('camera_frame'), 'launch', 'source.launch.py']),
            ]),
            launch_arguments={
                'source': 'video',
                'video_path': video_path,
                'camera_info_url': LaunchConfiguration('camera_info_url').perform(context),
                'loop': LaunchConfiguration('loop').perform(context),
            }.items()))

    actions.append(Node(
        package='board_recognition',
        executable='board_recognition_node',
        name='board_recognition',
        output='screen',
        parameters=[{
            'board_yaml': ParameterValue(board_yaml, value_type=str),
            'input_timeout_sec': ParameterValue(
                LaunchConfiguration('input_timeout_sec'), value_type=float),
            'axis_length_m': ParameterValue(
                LaunchConfiguration('axis_length_m'), value_type=float),
            'publish_debug_image': ParameterValue(
                LaunchConfiguration('publish_debug_image'), value_type=bool),
            'image_topic': ParameterValue(
                LaunchConfiguration('image_topic'), value_type=str),
            'camera_info_topic': ParameterValue(
                LaunchConfiguration('camera_info_topic'), value_type=str),
        }],
    ))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument(
            'source', default_value='video', choices=['video', 'live'],
            description='video: 起回放节点; live: 只起识别节点，订阅车端相机'),
        DeclareLaunchArgument(
            'video_path', default_value='',
            description='回放视频的绝对路径（source:=video 时必填）'),
        DeclareLaunchArgument(
            'camera_info_url', default_value='',
            description='与视频配套的标定文件 file:// 地址'),
        DeclareLaunchArgument(
            'loop', default_value='true', choices=['true', 'false'],
            description='视频放完后是否循环'),
        DeclareLaunchArgument(
            'board_yaml', default_value='',
            description='config/board.yaml 的绝对路径'),
        DeclareLaunchArgument(
            'input_timeout_sec', default_value='0.5',
            description='多久没有新图像就判定输入超时'),
        DeclareLaunchArgument(
            'axis_length_m', default_value='0.1',
            description='调试图上坐标轴箭头的长度（米）'),
        DeclareLaunchArgument(
            'publish_debug_image', default_value='true', choices=['true', 'false'],
            description='是否发布调试图'),
        DeclareLaunchArgument(
            'image_topic', default_value='/camera/front/capture',
            description='订阅的图像话题（live 模式下可指定实际相机话题）'),
        DeclareLaunchArgument(
            'camera_info_topic', default_value='/camera/front/camera_info',
            description='订阅的 CameraInfo 话题（live 模式下可指定实际标定话题）'),
        OpaqueFunction(function=launch_setup),
    ])
