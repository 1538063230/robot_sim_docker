#!/bin/bash

export ROS_MASTER_URI=http://localhost:11311
export ROS_HOSTNAME=localhost
export LD_LIBRARY_PATH=/opt/ros/noetic/lib:/opt/ros/noetic/lib/x86_64-linux-gnu:/root/catkin_ws/devel/lib:$LD_LIBRARY_PATH
export GAZEBO_PLUGIN_PATH=/opt/ros/noetic/lib:/root/catkin_ws/devel/lib:$GAZEBO_PLUGIN_PATH
export GAZEBO_MODEL_PATH=/root/catkin_ws/src/robot_sim/experiment/grasp/urdf/table_marble:/root/catkin_ws/src/robot_sim/experiment/grasp/urdf/coke_can:/opt/ros/noetic/share/gazebo_models:/opt/ros/noetic/share:/root/catkin_ws/src:$GAZEBO_MODEL_PATH
export GAZEBO_RESOURCE_PATH=/opt/ros/noetic/share/gazebo-11:$GAZEBO_RESOURCE_PATH
export GAZEBO_MODEL_DATABASE_URI=""
export PATH=/opt/ros/noetic/bin:/root/catkin_ws/devel/bin:$PATH

source /opt/ros/noetic/setup.bash
source /root/catkin_ws/devel/setup.bash

echo "=== 启动 grasp_world.launch ==="
roslaunch robot_sim grasp_world.launch &

echo "=== 等待系统启动 ==="
sleep 30

echo "=== 加载控制器 ==="
python3 -c "
import rospy
from controller_manager_msgs.srv import LoadController, SwitchController

rospy.init_node('controller_starter')

rospy.wait_for_service('/controller_manager/load_controller', timeout=30)
load_srv = rospy.ServiceProxy('/controller_manager/load_controller', LoadController)

rospy.wait_for_service('/controller_manager/switch_controller', timeout=30)
switch_srv = rospy.ServiceProxy('/controller_manager/switch_controller', SwitchController)

try:
    resp = load_srv(name='arm_controller')
    print('Loaded arm_controller:', resp.ok)
except Exception as e:
    print('Error loading arm_controller:', e)

try:
    resp = switch_srv(start_controllers=['arm_controller'], stop_controllers=[], strictness=0)
    print('Started arm_controller:', resp.ok)
except Exception as e:
    print('Error starting arm_controller:', e)

try:
    resp = load_srv(name='gripper')
    print('Loaded gripper:', resp.ok)
except Exception as e:
    print('Error loading gripper:', e)

try:
    resp = switch_srv(start_controllers=['gripper'], stop_controllers=[], strictness=0)
    print('Started gripper:', resp.ok)
except Exception as e:
    print('Error starting gripper:', e)
"

echo "=== 启动几何方法抓取节点 ==="
rosrun robot_sim geometric_method_grasp &

echo "=== 等待抓取节点启动 ==="
sleep 5

echo "=== 系统启动完成 ==="
