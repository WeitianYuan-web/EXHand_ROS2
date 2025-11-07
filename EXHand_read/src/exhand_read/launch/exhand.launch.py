"""
手部控制器节点 Launch 文件

启动 exhand_node 节点，支持参数配置。
"""

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    """
    生成 Launch 描述
    
    Returns:
        LaunchDescription: Launch 描述对象
    """
    
    # 声明 Launch 参数
    port_arg = DeclareLaunchArgument(
        'port',
        default_value='/dev/ttyUSB0',
        description='串口设备路径（如 /dev/ttyUSB0 或 COM3）'
    )
    
    baudrate_arg = DeclareLaunchArgument(
        'baudrate',
        default_value='115200',
        description='串口波特率'
    )
    
    timeout_arg = DeclareLaunchArgument(
        'timeout',
        default_value='1.0',
        description='串口超时时间（秒）'
    )
    
    publish_rate_arg = DeclareLaunchArgument(
        'publish_rate',
        default_value='20.0',
        description='数据发布频率（Hz）'
    )
    
    auto_enable_arg = DeclareLaunchArgument(
        'auto_enable',
        default_value='true',
        description='是否自动启用数据帧模式和传感器/映射数据推送'
    )
    
    # 创建节点
    exhand_node = Node(
        package='exhand_read',
        executable='exhand_node',
        name='exhand_node',
        output='screen',
        parameters=[{
            'port': LaunchConfiguration('port'),
            'baudrate': LaunchConfiguration('baudrate'),
            'timeout': LaunchConfiguration('timeout'),
            'publish_rate': LaunchConfiguration('publish_rate'),
            'auto_enable': LaunchConfiguration('auto_enable'),
        }],
        remappings=[
            # 可以在这里添加话题重映射
            # ('/exhand/sensor_data', '/custom/sensor_data'),
        ]
    )
    
    # 启动信息
    launch_info = LogInfo(
        msg=[
            '启动手部控制器节点\n',
            '  串口: ', LaunchConfiguration('port'), '\n',
            '  波特率: ', LaunchConfiguration('baudrate'), '\n',
            '  发布频率: ', LaunchConfiguration('publish_rate'), ' Hz\n',
            '  自动启用: ', LaunchConfiguration('auto_enable')
        ]
    )
    
    return LaunchDescription([
        port_arg,
        baudrate_arg,
        timeout_arg,
        publish_rate_arg,
        auto_enable_arg,
        launch_info,
        exhand_node,
    ])

