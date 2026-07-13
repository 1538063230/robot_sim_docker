# 基于 ROS 的机器人仿真环境 (Docker 部署版)

基于 ROS 搭建的机器人仿真环境。其中设计了机器人研究过程中需要预先进行的几个重要实验如各种标定(相机标定，深度图配准，手眼标定)，还在仿真环境中实现了两种抓取算法的仿真，一种是传统方法(几何方法)一种是机器学习的方法(GPD)，最后一个实验是模拟机械臂采集数据的场景。

本仓库在 [Suyixiu/robot_sim](https://github.com/Suyixiu/robot_sim) 的基础上，将整个仿真环境封装到 **Docker** 中，免去繁琐的环境搭建过程，一条命令即可运行。原项目视频链接 --> [Bilibili](https://www.bilibili.com/video/BV19f4y1h73E) & [YouTube](https://youtu.be/Ky5vFTKUd1w)

| 项目 | 说明 |
| --- | --- |
| 原作者 | 苏一休 ([Suyixiu/robot_sim](https://github.com/Suyixiu/robot_sim)) |
| 本仓库 | 在原项目基础上增加 Docker 部署，适配 ROS Noetic |
| 基础镜像 | `osrf/ros:noetic-desktop-full` |
| 测试环境 | Ubuntu 20.04 + NVIDIA GPU + Docker |

> 非常感谢原作者苏一休的无私奉献，以及 aruco_ros、easy_handeye、universal_robot、gazebo-pkgs、GPD 等项目作者的贡献。

## 目录

- [Docker 快速开始](#docker-快速开始)
- [项目结构](#项目结构)
- [在仿真环境中进行相机标定](#在仿真环境中进行相机标定)
- [在仿真环境中进行深度图配准](#在仿真环境中进行深度图配准)
- [在仿真环境中进行手眼标定](#在仿真环境中进行手眼标定)
- [在仿真环境中抓取](#在仿真环境中抓取)
  - [基于几何方法的抓取](#基于几何方法的抓取)
  - [基于机器学习方法的抓取](#基于机器学习方法的抓取)
- [在仿真环境中进行数据采集](#在仿真环境中进行数据采集)
- [常见问题](#常见问题)

## Docker 快速开始

### 环境要求

- Docker（建议 20.10+）
- NVIDIA 显卡 + [NVIDIA Container Toolkit](https://docs.nvidia.com/datacenter/cloud-native/container-toolkit/install-guide.html)（用于 Gazebo/RVIZ 硬件加速）
- X11（用于显示 Gazebo/RVIZ 图形界面，Linux 桌面自带）

### 一键启动（几何方法抓取）

```bash
# 进入项目目录
cd robot_sim_docker

# 赋予脚本执行权限（首次）
chmod +x start_all.sh start_grasp.sh start_ros.sh

# 一键启动：自动构建镜像 + 启动容器 + 运行抓取实验
./start_all.sh
```

启动后在 RVIZ 中可以看到机械臂和抓取环境，在 `rqt_reconfigure` 中勾选 `enable_move_and_grasp_flag` 即可触发抓取。

### 脚本说明

| 脚本 | 作用 |
| --- | --- |
| `start_all.sh` | 一键启动：清理残留进程 → 构建 Docker 镜像 → 创建容器 → 启动 grasp_world + 几何方法抓取节点 |
| `start_grasp.sh` | 在已存在的容器中启动抓取实验（支持 `./start_grasp.sh clean` 清理进程） |
| `start_ros.sh` | 容器内 ROS 环境初始化脚本（设置环境变量、加载控制器、启动节点） |

### 手动使用 Docker

如果不使用脚本，也可以手动操作：

```bash
# 构建镜像（首次或代码更新后）
docker build -t robot_sim_image .

# 启动容器（需要 X11 转发以显示图形界面）
xhost +local:docker
docker run -d --name robot_sim_container --gpus all \
    -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all \
    -e DISPLAY=$DISPLAY -e QT_X11_NO_MITSHM=1 \
    -e GAZEBO_MODEL_DATABASE_URI="" \
    -v /tmp/.X11-unix:/tmp/.X11-unix \
    --network host --privileged robot_sim_image tail -f /dev/null

# 进入容器执行 ROS 命令
docker exec -it robot_sim_container bash
# 容器内：
source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash
roslaunch robot_sim grasp_world.launch
```

## 项目结构

```
robot_sim_docker/
├── catkin_src/                # robot_sim 源码包（独立备份）
├── catkin_ws/                 # Catkin 工作空间
│   └── src/                   # 源码（含第三方依赖包，Docker 构建使用）
│       ├── robot_sim/         # 本项目核心功能包
│       ├── aruco_ros/         # ArUco 二维码识别
│       ├── easy_handeye/      # 手眼标定
│       ├── universal_robot/   # UR 机械臂
│       ├── dh_robotics_gripper/  # 大寰 AG-95 抓手
│       ├── gazebo-pkgs/       # Gazebo 抓取插件（解决抖动）
│       ├── trac_ik_kinematics_plugin/  # TRAC-IK 逆运动学
│       └── ...
├── docs/                      # 媒体资源（图片/视频，后续更新）
├── Dockerfile                 # Docker 镜像构建文件
├── .dockerignore
├── start_all.sh               # 一键启动脚本
├── start_grasp.sh             # 抓取实验启动脚本
├── start_ros.sh               # 容器内 ROS 初始化脚本
└── RVIZ卡顿排查与Docker构建修复.md  # 问题排查文档
```

## 在仿真环境中进行相机标定

首先是将相机模型还有标定板模型 load 进来

```bash
# 容器内执行
roslaunch robot_sim camera_calibration.launch
```

之后便可以看到 RealSense D435i RGBD 相机与标定板，其中这里使用的是 7x6 内角点，块块大小 0.01m 的标定板。若想使用其他尺寸的标定板可更改 `experiment/camera_calibration/urdf/create_chessboard.py` 脚本中的标定板参数后运行以在 `experiment/camera_calibration/urdf` 目录下生成你所需要的标定板，随后修改 `camera_calibration.launch` 要 load 的标定板即可。

其中相机的 URDF 文件中使用的相机插件设置的相机视角是 57°，图像分辨率是 1280x720，所以根据相机内参各个参数的定义算出该相机模型的内参真实值。这个计算与 `camera_info` 这个 topic 中的信息一致。

此时相机已以 30 帧往外发布图像信息。可以使用 ROS 自带的标定包来进行实时的标定，也可以把图片保存下来后用相机标定工具如 Matlab 中的相机标定包进行内参的计算。

```bash
rosrun camera_calibration cameracalibrator.py --size 7x6 --square 0.01 image:=/camera/rgb/image_raw camera:=/camera/rgb     # RGB相机
rosrun camera_calibration cameracalibrator.py --size 7x6 --square 0.01 image:=/camera/ir/image_raw camera:=/camera/ir       # IR相机
```

接下来是移动标定板，程序中设定的是 1 秒钟产生一个随机位置并移动标定板，若相机能正确识别出标定板角点则将此时的照片保存，有深度图，红外相机的图还有 RGB 图存放在 `save_checkboard_img` 目录中。当你觉得采的图片足够多之后即可停止这个程序。

```bash
rosrun robot_sim camera_calibration
```

这里提供了一个 python 脚本 `camera_calibration.py`，位于 `robot_sim/experiment/camera_calibration/scripts`，用于载入前面保存的图片以计算 RGB 相机与 IR 相机的内参。

```bash
cd /root/catkin_ws/src/robot_sim/experiment/camera_calibration/scripts
python3 camera_calibration.py
```

## 在仿真环境中进行深度图配准

此实验将用到实验一中采集的两个相机拍摄的标定板的图片，这里提供了一个 python 脚本 `depth_image_registration.py` 来计算配准矩阵并将其前两行存放在 `Registration_matrix.txt` 中。

```bash
cd /root/catkin_ws/src/robot_sim/experiment/depth_image_registration/scripts
python3 depth_image_registration.py
```

随后可以随便拿一对 RGB 图与深度图来观察配准矩阵对不对，因为后面会用到这个矩阵所以这里直接就是写成 CPP 了。

```bash
cd ../src
g++ ./depth_image_registration.cpp -o depth_image_registration $(pkg-config --cflags --libs opencv)
./depth_image_registration
```

## 在仿真环境中进行手眼标定

这里使用的手眼系统属于眼在手上的情况，即 eye on hand，首先将机械臂的 moveit 功能包跑起来，其中加载了 UR10 机械臂、大寰机器人的 AG-95 二指抓手还有 D435i RGBD 相机安装在 UR10 机械臂的末端。这里的手的 link 是 `yixiuge_ee_link`，眼的 link 是相机的 RGB 光学 frame `camera_rgb_optical_frame`。标定用到的 ArUco 二维码的大小是 0.2m，ID 是 582。

```bash
roslaunch yixiuge_ur10_moveit_config yixiuge_ur_moveit.launch
```

需要等 moveit 加载完之后再加载手眼标定包，因为大寰的二指抓手开起来有点费时，如果马上开 hand_eye_calibration 的话可能因为找不到 moveit 的 group 而报错。

```bash
roslaunch robot_sim hand_eye_calibration.launch
```

之后请参照视频中的操作进行操作最后可以算出手眼矩阵。设计的 17 个点一般情况下不会全部满足，可以通过 RVIZ 中的 moveit 的球拖动机械臂到其他位置以采集更多的数据从而使标定结果更加准确。

手眼标定完成点击 save 后数据会保存在 `~/.ros/easy_handeye/` 的 `easy_handeye_eye_on_hand.yaml` 中，运行下面的 launch 文件来观察标定的结果

```bash
roslaunch yixiuge_ur10_moveit_config yixiuge_ur_moveit.launch
roslaunch robot_sim hand_eye_calibration_result.launch
```

## 在仿真环境中抓取

这里设计了两种方法的抓取，一种是使用传统的几何方法识别抓取点的抓取([参考论文](https://link.springer.com/article/10.1023/A:1008381314159))，一种是基于机器学习的抓取([GPD](https://github.com/atenpas/gpd))

### 基于几何方法的抓取

先把机械臂和抓取环境 load 进来随后启动抓取。

```bash
roslaunch robot_sim grasp_world.launch
cd /root/catkin_ws/                                # 这是必要的
rosrun robot_sim geometric_method_grasp             # 因为这里要加载 mask 所以路径要对
```

我们这里提供的方法主要原理是先将物体从桌面分割，这里的分割使用的是直接将相机当前画面减去一个 mask，然后设置阈值二值化。因为是仿真环境所以这样做还是比较稳定的。分割出物体之后便是滤波然后提取轮廓，膨胀后再腐蚀以连接成闭合的轮廓，随后选择最大的轮廓作为机械臂要抓取的物体。计算轮廓的一阶矩得到物体的重心，随后使用 PCA 计算轮廓的主方向和垂直主方向的副方向，随后计算轮廓的最小外接矩形，找到抓取点并绘制抓取矩形框。详细实现请见代码。

> 使用 Docker 时，可直接运行 `./start_all.sh` 一键启动此实验。

### 基于机器学习方法的抓取

这里使用的是 atenpas 的 [GPD](https://github.com/atenpas/gpd) 这个方法，具体原理可见[论文](https://arxiv.org/abs/1706.09911)。在搭建 GPD 库的时候你可能会遇到某些问题，倘若 GPD 2.0.0 版本出现问题则建议使用 GPD 1.5.0。

```bash
roslaunch robot_sim grasp_world.launch
roslaunch robot_sim gpd_run.launch type:=2 topic:=/cloud_sample
rosrun robot_sim GPD_method_grasp
```

如果你不想使用 GPD 那就直接把 CMakeLists 里面的有关 GPD 的都注释掉即可。

### 关于 gazebo 中抓手抓取物体会莫名抖动

这是因为抓手的控制是位置控制而不是力控制所造成的。我们使用 JenniferBuehler 编写的 gazebo 插件 [gazebo-pkgs](https://github.com/JenniferBuehler/gazebo-pkgs) 来解决这个问题。具体原理是插件会检测手指与物体接触，设定一些阈值当达到条件之后将物体与抓手的相对位置进行固定并失能物体的 collision 属性从而解决这一抖动的问题。

## 在仿真环境中进行数据采集

主要原理是围绕物体生成若干个位姿，随后驱动机械臂运动到指定位姿之后拍照，保存数据

```bash
roslaunch robot_sim data_collection.launch
cd /root/catkin_ws/                                # 这是必要的
rosrun robot_sim data_collection
```

其中采样点的多少以及位置等都是可以人为调节的。

## 常见问题

- **RVIZ 卡顿 / Docker 构建失败**：参见 [RVIZ卡顿排查与Docker构建修复.md](RVIZ卡顿排查与Docker构建修复.md)
- **图形界面无法显示**：确保宿主机执行了 `xhost +local:docker`，并正确挂载了 `/tmp/.X11-unix`
- **Gazebo 模型加载慢**：已设置 `GAZEBO_MODEL_DATABASE_URI=""` 禁止在线下载模型，所需模型均已打包在工作空间中
- **重新构建镜像**：代码更新后执行 `docker rmi robot_sim_image` 删除旧镜像，再运行 `./start_all.sh` 重新构建

## 致谢

本仓库基于以下开源项目，感谢所有原作者的无私奉献：

- [Suyixiu/robot_sim](https://github.com/Suyixiu/robot_sim) - 原仿真环境
- [aruco_ros](https://github.com/pal-robotics/aruco_ros) - ArUco 二维码识别
- [easy_handeye](https://github.com/IFL-CAMP/easy_handeye) - 手眼标定
- [universal_robot](https://github.com/ros-industrial/universal_robot) - UR 机械臂
- [gazebo-pkgs](https://github.com/JenniferBuehler/gazebo-pkgs) - Gazebo 抓取插件
- [GPD](https://github.com/atenpas/gpd) - 抓取位姿检测
- [TRAC-IK](https://bitbucket.org/traclabs/trac_ik.git) - 逆运动学求解
