# RVIZ 卡顿排查与 Docker 镜像构建修复记录

> 日期：2026-06-25
> 环境：Ubuntu + NVIDIA RTX 2080 SUPER（180Hz 显示器）+ ROS1 Noetic（Docker 容器）

---

## 一、问题现象

Docker 中通过 `./start_all.sh` 启动的 UR10 机械臂 RVIZ 界面卡顿，不像高帧率该有的流畅度。

---

## 二、排查链路与结论

### 2.1 排除硬件/渲染问题

| 检查项 | 结果 | 结论 |
|--------|------|------|
| GPU 渲染 | RTX 2080 SUPER, OpenGL 4.6, direct rendering: Yes | ✅ 正在使用 GPU，非软件渲染 |
| RVIZ 加载的 GL 库 | `libGLX_nvidia.so`、`libnvidia-glcore.so` | ✅ 走 NVIDIA，未走 llvmpipe |
| 显示器刷新率 | 180Hz | 高刷屏，低帧率会很明显 |
| `prime-select` | on-demand | 不影响（已确认用 NVIDIA） |

**结论**：硬件和 GPU 渲染正常，卡顿另有原因。

### 2.2 资源占用定位（核心）

容器内进程 CPU 占用：

| 进程 | CPU% | 说明 |
|------|------|------|
| **geometric_method_grasp** | **183%** | 抓取节点疯狂吃 CPU（近 2 核）|
| gzserver | 100% | Gazebo 物理引擎（正常满载）|
| gzclient | 24% | Gazebo GUI |
| rviz | 7.9% | RVIZ 本身 CPU 占用很低 |

RVIZ 自己只占 7.9% CPU 却感觉卡 → 被 `geometric_method_grasp`（183%）抢占 CPU 所致。

### 2.3 根本原因

#### 原因 1：抓取节点主循环 1000Hz 空转（主因）

[main.cpp](catkin_ws/src/robot_sim/experiment/grasp/geometric_method/src/main.cpp#L29) 原代码：

```cpp
ros::AsyncSpinner spinner(4);     // 已开 4 个异步回调线程
spinner.start();
ros::Rate loop_rate(1000);          // 主循环 1000Hz 空转！
```

- 相机图像才 30Hz，主循环以 1000Hz 空转等 flag，**99.97% 的时间在疯狂空跑吃 CPU**
- 第 104 行 `ros::spinOnce()` 与 `AsyncSpinner(4)` 功能重复，多余
- 顺带发现源码遗留 bug：`image_mutex`/`result_mutex`/`current_rgb_img` 等变量在 `recognize.h` 声明为 extern（注释写"由main.cpp提供"），但 main.cpp 从未定义，之前靠旧 build 缓存掩盖

#### 原因 2：RVIZ 帧率被限制为 30 FPS

[moveit.rviz](catkin_ws/src/yixiuge_ur10_moveit_config/launch/moveit.rviz#L555) `Frame Rate: 30`，180Hz 屏上显得卡。

#### 原因 3：start_all.sh 误导性环境变量

[start_all.sh](start_all.sh#L70) 原有 `LIBGL_ALWAYS_SOFTWARE=1`（强制软件渲染）。实测对 NVIDIA GLVND 架构不生效（RVIZ 实际用了 GPU），但是误导性隐患。

---

## 三、修复内容

### 3.1 main.cpp（核心）

1. `ros::Rate loop_rate(1000)` → `30`（匹配相机帧率，消除空转）
2. 删除与 `AsyncSpinner` 重复的 `ros::spinOnce()`
3. 补上缺失的全局变量定义：

```cpp
// 全局变量定义（供 recognize.cpp 使用，见 recognize.h 的 extern 声明）
std::mutex image_mutex;
bool new_image_available = false;
cv::Mat current_rgb_img, current_depth_img;
std::mutex result_mutex;
cv::Mat result_img, rgb_diff_img, canny_img, contour_img;
```

### 3.2 moveit.rviz

`Frame Rate: 30` → `60`

### 3.3 start_all.sh

删除 `LIBGL_ALWAYS_SOFTWARE=1`、`MESA_GL_VERSION_OVERRIDE=3.3`、`SVGA_VGPU10=0` 等误导性环境变量。

### 3.4 修复效果

| 进程 | 修复前 CPU | 修复后 CPU | 变化 |
|------|-----------|-----------|------|
| geometric_method_grasp | 183% | 21.6% | ↓88% |

---

## 四、Docker 镜像构建问题（"改完代码跑最新"未实现）

### 4.1 现象

修改源码后 `docker build` 重建镜像，但验证发现**镜像里的可执行文件没包含代码改动**。

### 4.2 根本原因

**没有 `.dockerignore`**，宿主机的 `catkin_ws/build` 和 `devel`（旧编译产物）被 `COPY` 进镜像，`catkin_make` 命中旧缓存，**跳过了对改动源码的重新编译**。

旧镜像"构建成功"是假象，缓存还掩盖了两个真实问题：
1. 依赖缺失：`easy_handeye` 需要 `visp_hand2eye_calibration`，镜像里没装
2. 第三方包编译不过：`gazebo-pkgs/gazebo_state_plugins` 与新版 Gazebo 的 `Box()` API 不兼容

### 4.3 修复

| 文件 | 修改 | 作用 |
|------|------|------|
| [.dockerignore](.dockerignore) | 排除 `build`/`devel`/`logs`/`install` | 强制每次 build 从源码干净编译 |
| [Dockerfile:21](Dockerfile#L21) | 补装 `ros-noetic-visp-hand2eye-calibration` | 修复 easy_handeye 缺失依赖 |
| `catkin_ws/src/gazebo-pkgs/CATKIN_IGNORE` | 新建空文件 | 跳过编译不过的第三方包（一直没用到）|

### 4.4 验证证据

从新镜像启动临时容器验证：

| 验证项 | 结果 | 说明 |
|--------|------|------|
| 源码含修改 | `loop_rate(30)` 存在 | ✅ 最新源码已进镜像 |
| 可执行文件时间戳 | 刚构建时间 | ✅ 重新编译了 |
| **nm 符号验证** | `current_rgb_img`、`image_mutex` 符号存在 | ✅ **铁证：代码改动已编译进二进制** |
| gazebo-pkgs | 无库 | ✅ 被正确跳过 |

---

## 五、标准流程（以后改代码就这样）

```bash
cd ~/桌面/ROS2_20260607/robot_sim_docker

# 1. 改代码（catkin_ws/src/ 下任意文件）

# 2. 重建镜像（会从零编译你的代码，确保最新）
docker build -t robot_sim_image .

# 3. 重启容器（删旧容器、用新镜像建新容器）
./start_all.sh
```

### 流程保障
- `.dockerignore` 排除编译产物 → `catkin_make` 每次从源码干净编译
- `Dockerfile` 装全依赖 → `easy_handeye` 能编译
- `CATKIN_IGNORE` 跳过 `gazebo-pkgs` → 避免第三方包编译报错

---

## 六、涉及修改的文件清单

| 文件 | 改动 |
|------|------|
| `catkin_ws/src/robot_sim/experiment/grasp/geometric_method/src/main.cpp` | loop_rate 1000→30，去 spinOnce，补全局变量定义 |
| `catkin_ws/src/yixiuge_ur10_moveit_config/launch/moveit.rviz` | Frame Rate 30→60 |
| `start_all.sh` | 删除误导性环境变量 |
| `.dockerignore` | 新建，排除编译产物 |
| `Dockerfile` | 补装 visp-hand2eye-calibration |
| `catkin_ws/src/gazebo-pkgs/CATKIN_IGNORE` | 新建，跳过编译不过的第三方包 |
