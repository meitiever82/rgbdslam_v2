# rgbdslam ROS 2 - TUM Dataset Demo 使用说明

## 快速启动

### 方法 1: 使用 Launch 文件（推荐）

**终端 1 - 启动 rgbdslam:**
```bash
cd /home/steve/vslam_ws
source install/setup.bash
ros2 launch rgbdslam rgbdslam_tum_demo.launch.py
```

**终端 2 - 播放数据集:**
```bash
cd <你的数据集目录>
ros2 bag play rgbd_dataset_freiburg1_xyz --clock --loop
```

### 方法 2: 手动启动

**终端 1 - 启动 rgbdslam:**
```bash
cd /home/steve/vslam_ws
source install/setup.bash
ros2 run rgbdslam rgbdslam_node --ros-args \
  -p use_sim_time:=true \
  -p rgbdslam/config/topic_image_depth:=/camera/depth/image
```

**终端 2 - 播放数据集:**
```bash
ros2 bag play <bag_file> --clock --loop
```

## 重要参数说明

### 关键修复
**深度图像话题必须设置为**: `/camera/depth/image`

原因: TUM 数据集使用 `/camera/depth/image`，而不是默认的 `/camera/depth_registered/sw_registered/image_rect_raw`

### Launch 文件参数

可以在启动时自定义参数：

```bash
ros2 launch rgbdslam rgbdslam_tum_demo.launch.py \
  use_sim_time:=true \
  depth_topic:=/camera/depth/image \
  rgb_topic:=/camera/rgb/image_color \
  camera_info_topic:=/camera/rgb/camera_info
```

### 常用话题

查看输出点云：
```bash
ros2 topic echo /rgbdslam/batch_clouds
ros2 topic list | grep rgbdslam
```

监控系统状态：
```bash
# 查看图像发布频率
ros2 topic hz /camera/rgb/image_color

# 查看话题信息
ros2 topic info /camera/depth/image
```

## 控制命令

暂停/继续处理：
```bash
ros2 service call /rgbdslam/ros_ui_b rgbdslam/srv/RgbdslamRosUiB "{command: 'pause', value: false}"
```

保存点云：
```bash
ros2 service call /rgbdslam/ros_ui_s rgbdslam/srv/RgbdslamRosUiS "{command: 'save_cloud'}"
```

## 验证成功运行

正常运行时应该看到：
```
[INFO] [rgbdslam]: First RGBD-Data Received
[INFO] [rgbdslam]: Feature 2d size: 584, 3D: 584
[INFO] [rgbdslam]: Adding initial node with id 0
[INFO] [rgbdslam]: RANSAC found a valid transformation with 261 inliers
[INFO] [rgbdslam]: Added Edge between 0 and 1. Inliers: 261
[WARN] [rgbdslam]: Loop Closures: 3, Sequential Edges: 18
[WARN] [rgbdslam]: G2O Statistics: 7 cameras, 21 edges...
```

## 常见问题

### 1. 没有数据处理？
- 检查 `use_sim_time:=true` 是否设置
- 检查 bag play 是否使用了 `--clock` 参数
- 检查深度话题是否正确：`/camera/depth/image`

### 2. TF_OLD_DATA 警告？
- 必须使用 `use_sim_time:=true`
- 必须使用 `--clock` 参数播放 bag

### 3. 回调不触发？
- 验证话题名称：`ros2 topic list | grep camera`
- 验证订阅者：`ros2 topic info /camera/depth/image`

## TUM 数据集下载

官方网站：http://vision.in.tum.de/data/datasets/rgbd-dataset/download

推荐数据集：
- freiburg1_xyz (小型桌面场景)
- freiburg1_desk (办公桌场景)
- freiburg2_desk (更大场景)

## ROS 2 迁移说明

本项目已从 ROS 1 完全迁移到 ROS 2 Humble，主要修改：
- ✅ 所有 ROS API 更新 (rclcpp)
- ✅ message_filters 时间同步
- ✅ tf2 变换系统
- ✅ 服务接口迁移
- ✅ 参数系统更新

核心修复：
- 修正深度图像话题配置
- 添加 message_filters slop 参数（1.0秒）
- 初始化 TF broadcaster
- 迁移所有回调函数