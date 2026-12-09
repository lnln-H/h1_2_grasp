# 头部相机

本机头部 D435i 通过 USB 3 接 PC4。先连接相机，再启动采集。

## PC4：启动采集

使用已有驱动环境，保持终端运行。此序列号仅对应本机头部相机。

```bash
source /opt/ros/humble/setup.bash
export ROS_DOMAIN_ID=0 ROS_LOCALHOST_ONLY=0
ros2 launch realsense2_camera rs_launch.py \
  camera_namespace:=camera camera_name:=head \
  serial_no:=_337122072045 \
  enable_color:=true enable_depth:=true \
  rgb_camera.color_profile:=640x480x15 \
  depth_module.depth_profile:=640x480x15 \
  align_depth.enable:=true pointcloud.enable:=false
```

控制电脑按[查看器启动命令](../README.md)运行，在图像页勾选头部彩色/深度。
在 PC4 相机终端按 Ctrl+C 关闭采集。

双腕相机按[真机流程](../../README.md)在 PC5 启动。
