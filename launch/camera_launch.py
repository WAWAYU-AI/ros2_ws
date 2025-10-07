import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch_ros.actions import Node

def generate_launch_description():
    package_name = 'my_hik_camera'
    executable_name = 'hik_camera_node' 

    pkg_share_dir = get_package_share_directory(package_name)

    # === 配置文件路径 ===
    rviz_config_file = os.path.join(pkg_share_dir, 'config', 'view_camera.rviz')
    camera_calib_file = os.path.join(pkg_share_dir, 'config', 'hik_camera.yaml')

    # === Hikvision 相机节点 ===
    hik_camera_node = Node(
        package=package_name,
        executable=executable_name,
        name='hik_camera_node',
        output='screen',
        emulate_tty=True,
        parameters=[{
            # =================================================================
            # === 参数已为 640x480 @ USB 2.0 优化 ===
            # =================================================================
            
            # --- 1. 设置分辨率 ---
            'width': 640,
            'height': 480,

            # --- 2. 帧率控制 (防止撑爆USB 2.0带宽) ---
            'frame_rate_enable': True,
            'frame_rate': 180.0,
            
            # --- 3. 曝光时间 ---
            'exposure_time': 8000.0,
            
            # --- 4. 图像格式 ---
            'pixel_format': 'BayerRG8',

            # --- 其他通用参数 ---
            'gain': 5.0,
            'frame_id': 'camera_link',
            'camera_topic_name': 'image_raw',

            # === 自动加载包内标定文件 ===
            'camera_info_url': f'file://{camera_calib_file}',

            'sdk_buffer_count': 8,   # 保持较大的SDK缓存以提高稳定性
        }]
    )

    # === RViz 可视化 ===
    rviz_node = Node(
        package='rviz2',
        executable='rviz2',
        name='rviz2',
        arguments=['-d', rviz_config_file],
        output='screen'
    )

    return LaunchDescription([
        hik_camera_node,
        rviz_node
    ])
