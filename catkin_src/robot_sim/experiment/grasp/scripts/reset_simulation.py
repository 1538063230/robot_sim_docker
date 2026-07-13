#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
UR10 仿真一键重置节点
提供 /simulation/reset_all 等 ROS service

核心策略：
- 重置全部：直接调用 /gazebo/reset_world（最可靠，重置所有模型到初始状态）
- 重置机械臂：set_model_configuration + set_model_state
- 重置物体：逐个 set_model_state
"""

import rospy
import subprocess
import threading
from std_srvs.srv import Empty, EmptyRequest, EmptyResponse
from gazebo_msgs.srv import (
    SetModelState, SetModelStateRequest,
    SetModelConfiguration, SetModelConfigurationRequest,
)
from geometry_msgs.msg import Point, Quaternion, Vector3


# Home 位关节角度 (弧度)
HOME_JOINTS = {
    'shoulder_pan_joint': 0.0,
    'shoulder_lift_joint': -1.5707963,
    'elbow_joint': 0.0,
    'wrist_1_joint': -1.5707963,
    'wrist_2_joint': 0.0,
    'wrist_3_joint': 0.0,
}

# 物体初始位置
OBJECT_INITIAL_STATES = {
    'table': {'pos': (0.0, 1.13, 0.0), 'ori': (0, 0, 0, 1)},
    'box': {'pos': (-0.13, 0.75, 1.2), 'ori': (0, 0, 0.9239, 0.3827)},
    'coke': {'pos': (-0.22, 0.88, 1.1), 'ori': (0.7071, 0, -0.1830, 0.6830)},
    'banana': {'pos': (-0.1, 0.65, 1.1), 'ori': (0.7071, 0, 0.6830, 0.1830)},
    'dropbox': {'pos': (-0.5, 0.25, 1.1), 'ori': (0, 0, 0.7071, 0.7071)},
}


def _set_model_state(model_name, pos, ori):
    try:
        srv = rospy.ServiceProxy('/gazebo/set_model_state', SetModelState)
        req = SetModelStateRequest()
        req.model_state.model_name = model_name
        req.model_state.pose.position = Point(*pos)
        req.model_state.pose.orientation = Quaternion(*ori)
        req.model_state.twist.linear = Vector3(0, 0, 0)
        req.model_state.twist.angular = Vector3(0, 0, 0)
        req.model_state.reference_frame = 'world'
        resp = srv(req)
        return resp.success
    except Exception as e:
        rospy.logwarn(f"  set_model_state {model_name} 失败: {e}")
        return False


def _set_arm_joints():
    try:
        srv = rospy.ServiceProxy('/gazebo/set_model_configuration', SetModelConfiguration)
        req = SetModelConfigurationRequest()
        req.model_name = 'yixiuge_ur10'
        req.urdf_param_name = 'robot_description'
        req.joint_names = list(HOME_JOINTS.keys())
        req.joint_positions = list(HOME_JOINTS.values())
        resp = srv(req)
        return resp.success
    except Exception as e:
        rospy.logwarn(f"  set_model_configuration 失败: {e}")
        return False


def _reset_dynreconf():
    """用 rosservice call 命令行重置 dynamic_reconfigure"""
    try:
        subprocess.run(
            ['rosservice', 'call', '/robot_sim/set_parameters',
             '{config: {bools: [{name: "enable_move_and_grasp_flag", value: false}, {name: "enable_moveit_flag", value: false}, {name: "enable_grasp_flag", value: false}, {name: "enable_move_obj_flag", value: false}, {name: "reset_obj_pos_flag", value: false}], doubles: [{name: "grasp_angle", value: 0.8}]}}'],
            timeout=5, capture_output=True, shell=False
        )
        rospy.loginfo("  已重置 dynamic_reconfigure")
    except Exception as e:
        rospy.logwarn(f"  重置 dynamic_reconfigure 失败: {e}")


class SimulationResetter:
    def __init__(self):
        rospy.init_node('simulation_resetter', anonymous=True)

        rospy.loginfo("等待 Gazebo 服务...")
        rospy.wait_for_service('/gazebo/set_model_state', timeout=30)
        rospy.wait_for_service('/gazebo/set_model_configuration', timeout=30)
        rospy.wait_for_service('/gazebo/reset_world', timeout=30)
        rospy.loginfo("Gazebo 服务已就绪")

        self.reset_all_srv = rospy.Service('/simulation/reset_all', Empty, self.handle_reset_all)
        self.reset_arm_srv = rospy.Service('/simulation/reset_arm', Empty, self.handle_reset_arm)
        self.reset_obj_srv = rospy.Service('/simulation/reset_objects', Empty, self.handle_reset_objects)

        rospy.loginfo("一键重置服务已就绪:")
        rospy.loginfo("  /simulation/reset_all     - 重置全部")
        rospy.loginfo("  /simulation/reset_arm     - 仅重置机械臂")
        rospy.loginfo("  /simulation/reset_objects - 仅重置物体位置")

    def handle_reset_all(self, req):
        # 在线程中执行，避免 ROS service callback 中调用其他 service 死锁
        t = threading.Thread(target=self._do_reset_all)
        t.start()
        return EmptyResponse()

    def _do_reset_all(self):
        rospy.loginfo("========== 一键重置 ==========")
        try:
            reset_world = rospy.ServiceProxy('/gazebo/reset_world', Empty)
            reset_world(EmptyRequest())
            rospy.loginfo("  已调用 /gazebo/reset_world")
        except Exception as e:
            rospy.logwarn(f"  reset_world 失败: {e}")

        rospy.sleep(0.5)
        _set_arm_joints()
        rospy.loginfo("========== 重置完成 ==========")

    def handle_reset_arm(self, req):
        t = threading.Thread(target=self._do_reset_arm)
        t.start()
        return EmptyResponse()

    def _do_reset_arm(self):
        rospy.loginfo("=== 重置机械臂 ===")
        _set_model_state('yixiuge_ur10', (0, 0, 0), (0, 0, 0, 1))
        rospy.sleep(0.2)
        _set_arm_joints()
        rospy.loginfo("=== 机械臂重置完成 ===")

    def handle_reset_objects(self, req):
        t = threading.Thread(target=self._do_reset_objects)
        t.start()
        return EmptyResponse()

    def _do_reset_objects(self):
        rospy.loginfo("=== 重置物体位置 ===")
        for name, state in OBJECT_INITIAL_STATES.items():
            _set_model_state(name, state['pos'], state['ori'])
            rospy.sleep(0.1)
        rospy.loginfo("=== 物体位置重置完成 ===")

    def spin(self):
        rospy.spin()


if __name__ == '__main__':
    try:
        node = SimulationResetter()
        node.spin()
    except rospy.ROSInterruptException:
        pass
