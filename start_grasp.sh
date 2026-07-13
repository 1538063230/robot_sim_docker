#!/bin/bash

CONTAINER_NAME="robot_sim_container"
CATKIN_WS="/root/catkin_ws"
ROS_LOG_DIR="/root/.ros/log"

cleanup() {
    echo "=== 清理残留进程 ==="
    docker exec $CONTAINER_NAME bash -c "
        pkill -f 'roscore' 2>/dev/null
        pkill -f 'roslaunch' 2>/dev/null
        pkill -f 'rosrun' 2>/dev/null
        pkill -f 'move_group' 2>/dev/null
        pkill -f 'geometric_method_grasp' 2>/dev/null
        pkill -f 'gzserver' 2>/dev/null
        pkill -f 'gzclient' 2>/dev/null
        pkill -f 'rviz' 2>/dev/null
        pkill -f 'rqt_reconfigure' 2>/dev/null
        rm -rf /root/.ros/roscore-* /root/.ros/rosout.log 2>/dev/null
        mkdir -p $ROS_LOG_DIR && chmod 777 $ROS_LOG_DIR
    "
    sleep 3
    echo "=== 清理完成 ==="
}

if [ "$1" = "clean" ]; then
    cleanup
    exit 0
fi

echo "=== 检查容器状态 ==="
if ! docker ps | grep -q "$CONTAINER_NAME"; then
    echo "启动容器..."
    docker start $CONTAINER_NAME
    sleep 5
fi

cleanup

echo "=== 启动 grasp_world.launch ==="
docker exec -d $CONTAINER_NAME bash -c "source /opt/ros/noetic/setup.bash && \
    source $CATKIN_WS/devel/setup.bash && \
    ROS_LOG_DIR=$ROS_LOG_DIR roslaunch robot_sim grasp_world.launch"

echo "=== 等待环境加载 (30秒) ==="
sleep 30

echo "=== 启动几何方法抓取节点 ==="
docker exec -d $CONTAINER_NAME bash -c "source /opt/ros/noetic/setup.bash && \
    source $CATKIN_WS/devel/setup.bash && \
    cd $CATKIN_WS && \
    ROS_LOG_DIR=$ROS_LOG_DIR rosrun robot_sim geometric_method_grasp"

echo "=== 等待节点启动 ==="
sleep 5

echo "=== 检查运行状态 ==="
docker exec $CONTAINER_NAME bash -c "source /opt/ros/noetic/setup.bash && rosnode list"

echo "=== 启动完成 ==="