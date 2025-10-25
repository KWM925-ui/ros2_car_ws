from launch import LaunchDescription
from launch_ros.actions import Node
from launch.substitutions import PathJoinSubstitution
from ament_index_python.packages import get_package_share_directory  

def generate_launch_description():
    pkg_share = get_package_share_directory('robot_competition')

    return LaunchDescription([
        # 1. 底盘驱动（轮式 + 编码器）
        Node(package='robot_competition', executable='qudon',name='qudon', output='screen'),
        Node(package='robot_competition', executable='get_imu_data',name='get_imu_data', output='screen'),

        # 2. 官方 EKF 融合（轮式+IMU） - 更新配置
        Node
        (
            package='robot_localization',
            executable='ekf_node',
            name='ekf_filter_node',
            output='screen',
            parameters=[PathJoinSubstitution([pkg_share, 'config', 'ekf_config.yaml'])],  # 使用配置文件
          ),

        #一共8个节点，分别是：
        Node(package='robot_competition', executable='states_steps',name='state_machine', parameters=[PathJoinSubstitution([pkg_share,'config','robot_params.yaml'])]),
        Node(package='robot_competition', executable='arm_control',name='arm_controller_node', parameters=[PathJoinSubstitution([pkg_share,'config','robot_params.yaml'])]),
        Node(package='robot_competition', executable='camera_driver',name='camera_driver', parameters=[PathJoinSubstitution([pkg_share,'config','robot_params.yaml'])]),
        Node(package='robot_competition', executable='qr_code_get',name='qr_code_get', parameters=[PathJoinSubstitution([pkg_share,'config','robot_params.yaml'])]),
        Node(package='robot_competition', executable='see_color',name='see_color', parameters=[PathJoinSubstitution([pkg_share,'config','robot_params.yaml'])]),
        Node(package='robot_competition', executable='color_circle',name='color_circle', parameters=[PathJoinSubstitution([pkg_share,'config','robot_params.yaml'])]),
        Node(package='robot_competition', executable='qudon',name='qudon', parameters=[PathJoinSubstitution([pkg_share,'config','robot_params.yaml'])]),
        Node(package='robot_competition', executable='get_imu_data',name='get_imu_data', parameters=[PathJoinSubstitution([pkg_share,'config','robot_params.yaml'])]),

        # 3. 机械臂
        Node(package='robot_competition', executable='arm_control',name='arm_control', output='screen'),

        # 4. 主状态机
        Node(package='robot_competition', executable='states_steps',name='states_steps', output='screen'),

        # 5. 视觉全家桶（仅保留必要的视觉节点）
        Node(package='robot_competition', executable='camera_driver',name='camera_driver', output='screen'),
        Node(package='robot_competition', executable='qr_code_get',name='qr_code_get', output='screen'),
        Node(package='robot_competition', executable='see_color',name='see_color', output='screen'),
        Node(package='robot_competition', executable='color_circle',name='color_circle', output='screen'),
    ])