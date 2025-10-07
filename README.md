# my_hik_camera

Hikvision Camera Driver for ROS 2 Humble

本包为海康威视工业相机的 ROS 2 驱动，支持图像采集、相机标定与 RViz 可视化显示。

---

## 环境配置

1. **确保已安装 ROS 2 Humble：**

   ```bash
   source /opt/ros/humble/setup.bash
   ```

2. **安装依赖包：**

   ```bash
   sudo apt install ros-humble-rclcpp \
                    ros-humble-image-transport \
                    ros-humble-camera-info-manager \
                    ros-humble-cv-bridge \
                    ros-humble-sensor-msgs \
                    libopencv-dev
   ```

3. **将海康威视 SDK 解压到工作空间：**

   ```bash
   cd ~/ros2_ws
   mkdir -p HikSDK
   unzip CH-HCNetSDKV6*.zip -d HikSDK
   ```

4. **确认 SDK 头文件与库路径正确：**

   * 头文件：`~/ros2_ws/HikSDK/Include/MvCameraControl.h`
   * 库文件：`~/ros2_ws/HikSDK/lib/`

---

## 编译步骤

1. **进入工作空间：**

   ```bash
   cd ~/ros2_ws
   ```

2. **清理旧构建缓存：**

   ```bash
   rm -rf build install log
   ```

3. **加载 ROS 环境：**

   ```bash
   source /opt/ros/humble/setup.bash
   ```

4. **编译本包：**

   ```bash
   colcon build --packages-select my_hik_camera --symlink-install
   ```

5. **加载安装结果：**

   ```bash
   source install/setup.bash
   ```

---

## 运行节点

1. **直接运行相机节点：**

   ```bash
   ros2 run my_hik_camera hik_camera_node
   ```

2. **通过 Launch 文件启动（推荐）：**

   ```bash
   ros2 launch my_hik_camera hik_camera_launch.py
   ```

3. **查看话题：**

   ```bash
   ros2 topic list
   ```

   输出应包含：

   ```
   /image_raw
   /image_raw/camera_info
   ```

---

## RViz 可视化

1. **自动启动方式：**
   运行 Launch 文件时会自动打开 RViz，并显示实时画面。

2. **手动启动：**

   ```bash
   rviz2 -d $(ros2 pkg prefix my_hik_camera)/share/my_hik_camera/config/view_camera.rviz
   ```

---

## 参数修改

运行时可通过以下命令动态调整参数，例如修改曝光时间：

```bash
ros2 param set /hik_camera_node exposure_time 10000.0
```

常用参数如下：

| 参数名           | 默认值      | 说明                           |
| ------------- | -------- | ---------------------------- |
| width         | 640      | 图像宽度                         |
| height        | 480      | 图像高度                         |
| frame_rate    | 180.0    | 帧率（开启 frame_rate_enable 时生效） |
| exposure_time | 8000.0   | 曝光时间（微秒）                     |
| pixel_format  | BayerRG8 | 图像像素格式                       |
| gain          | 5.0      | 相机增益                         |

---

## License

本项目使用 MIT License
版权所有 © 2025 wawayu

