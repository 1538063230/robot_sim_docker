#!/bin/bash

CONTAINER_NAME="robot_sim_container"
IMAGE_NAME="robot_sim_image"
CATKIN_WS="/root/catkin_ws"
ROS_LOG_DIR="/root/.ros/log"

cleanup_ros_resources() {
    echo "=== 清理残留进程和窗口 ==="

    echo "1. 清理宿主机上的ROS/Gazebo/RVIZ进程..."
    pkill -9 -f 'roscore' 2>/dev/null
    pkill -9 -f 'roslaunch' 2>/dev/null
    pkill -9 -f 'rosrun' 2>/dev/null
    pkill -9 -f 'move_group' 2>/dev/null
    pkill -9 -f 'gzserver' 2>/dev/null
    pkill -9 -f 'gzclient' 2>/dev/null
    pkill -9 -f 'gazebo' 2>/dev/null
    pkill -9 -f 'rviz' 2>/dev/null
    pkill -9 -f 'rqt_reconfigure' 2>/dev/null
    pkill -9 -f 'rqt' 2>/dev/null
    pkill -9 -f 'geometric_method_grasp' 2>/dev/null

    echo "2. 清理宿主机的僵尸/孤儿进程组..."
    for pid in $(ps -ef | grep -E 'roslaunch|gazebo|rviz|gzserver|gzclient|move_group|rosrun|roscore' | grep -v grep | awk '{print $2}'); do
        kill -9 -$pid 2>/dev/null
        kill -9 $pid 2>/dev/null
    done

    echo "3. 停止并删除旧容器..."
    docker stop $CONTAINER_NAME 2>/dev/null
    docker rm $CONTAINER_NAME 2>/dev/null

    echo "4. 清理ROS锁文件和临时文件..."
    rm -rf ~/.ros/roscore-* ~/.ros/rosout.log 2>/dev/null
    rm -rf /tmp/.X*-lock 2>/dev/null
    rm -rf /tmp/.docker.xauth 2>/dev/null

    echo "5. 等待系统资源释放..."
    sleep 3

    echo "=== 清理完成 ==="
}

build_image() {
    echo "=== 检查并构建Docker镜像 ==="
    if ! docker images | grep -q "$IMAGE_NAME"; then
        echo "镜像 $IMAGE_NAME 不存在，正在构建..."
        docker build -t $IMAGE_NAME .
        if [ $? -ne 0 ]; then
            echo "错误: 无法构建镜像 $IMAGE_NAME"
            exit 1
        fi
    else
        echo "镜像 $IMAGE_NAME 已存在，跳过构建"
    fi
}

create_container() {
    echo "=== 创建Docker容器 ==="
    xhost +local:docker 2>/dev/null
    
    XAUTH=/tmp/.docker.xauth
    touch $XAUTH
    xauth nlist $DISPLAY | sed -e 's/^..../ffff/' | xauth -f $XAUTH nmerge - 2>/dev/null

    docker run -d --name $CONTAINER_NAME --gpus all \
        -e NVIDIA_VISIBLE_DEVICES=all -e NVIDIA_DRIVER_CAPABILITIES=all \
        -e DISPLAY=$DISPLAY -e QT_X11_NO_MITSHM=1 \
        -e GAZEBO_MODEL_DATABASE_URI="" \
        -v /tmp/.X11-unix:/tmp/.X11-unix \
        --network host --privileged $IMAGE_NAME tail -f /dev/null

    if [ $? -ne 0 ]; then
        echo "错误: 无法创建容器 $CONTAINER_NAME"
        exit 1
    fi

    docker cp $XAUTH $CONTAINER_NAME:/root/.Xauthority 2>/dev/null

    sleep 5
    echo "容器创建成功"
}

start_grasp_world() {
    echo "=== 启动 grasp_world.launch (Gazebo + MoveIt + RVIZ) ==="
    docker exec -d \
        -e DISPLAY=$DISPLAY \
        -e XAUTHORITY=/root/.Xauthority \
        -e QT_X11_NO_MITSHM=1 \
        -e GAZEBO_MODEL_DATABASE_URI="" \
        -e GAZEBO_MODEL_PATH=/root/catkin_ws/src/robot_sim/experiment/grasp/urdf:/opt/ros/noetic/share/gazebo_models:/opt/ros/noetic/share:/root/catkin_ws/src \
        $CONTAINER_NAME bash -c "source /opt/ros/noetic/setup.bash && \
        source $CATKIN_WS/devel/setup.bash && \
        ROS_LOG_DIR=$ROS_LOG_DIR roslaunch robot_sim grasp_world.launch"

    echo "=== 等待环境加载 (预计需要5秒) ==="
    for i in {1..5}; do
        echo -ne "等待第 $i 秒\r"
        sleep 1
    done
    echo ""
}

start_grasp_node() {
    echo "=== 启动几何方法抓取节点 ==="
    docker exec -d \
        -e DISPLAY=$DISPLAY \
        -e QT_X11_NO_MITSHM=1 \
        $CONTAINER_NAME bash -c "source /opt/ros/noetic/setup.bash && \
        source $CATKIN_WS/devel/setup.bash && \
        cd $CATKIN_WS && \
        ROS_LOG_DIR=$ROS_LOG_DIR rosrun robot_sim geometric_method_grasp"

    echo "=== 等待抓取节点启动 ==="
    sleep 5
}

check_status() {
    echo "=== 检查运行状态 ==="
    docker exec $CONTAINER_NAME bash -c "source /opt/ros/noetic/setup.bash && rosnode list 2>/dev/null || echo 'ROS节点列表获取失败'"

    echo ""
    echo "=== 检查进程状态 ==="
    docker exec $CONTAINER_NAME bash -c "ps aux | grep -E 'gzserver|gzclient|move_group|geometric_method_grasp|rviz' | grep -v grep"

    echo ""
    echo "=== 检查控制器状态 ==="
    docker exec $CONTAINER_NAME bash -c "source /opt/ros/noetic/setup.bash && roscontrol list_controllers 2>/dev/null || echo '控制器列表获取失败'"
}

main() {
    echo "========================================"
    echo "  机器人仿真环境启动脚本"
    echo "  基于几何方法的抓取实验"
    echo "  无挂载模式 - 项目已打包进镜像"
    echo "========================================"
    echo ""

    cleanup_ros_resources

    build_image

    create_container

    start_grasp_world

    start_grasp_node

    check_status

    echo ""
    echo "========================================"
    echo "  启动完成！"
    echo ""
    echo "  在RVIZ中可以看到机械臂和抓取环境"
    echo "  在rqt_reconfigure中勾选 enable_move_and_grasp_flag 触发抓取"
    echo "========================================"
}

main "$@"