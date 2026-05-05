#!/usr/bin/python3.10
import rclpy
from rclpy.node import Node
from rclpy.action import ActionServer, CancelResponse, GoalResponse, ActionClient
from rclpy.callback_groups import ReentrantCallbackGroup
from rclpy.executors import MultiThreadedExecutor

import math
from pathlib import Path

import numpy as np
import time
import tf_transformations

# MoveIt 2 核心接口
from moveit_msgs.action import ExecuteTrajectory
from moveit_msgs.srv import GetCartesianPath
from moveit_msgs.msg import RobotTrajectory

from geometry_msgs.msg import Pose, PoseStamped, PointStamped
from patient_calibration.action import Moxibustion 
from tf2_ros import Buffer, TransformListener
from tf2_geometry_msgs import do_transform_point

class MoxibustionRealRobotServer(Node):
    def __init__(self):
        super().__init__('moxibustion_real_robot_server')
        
        # 1. TF 监听
        self.tf_buffer = Buffer()
        self.tf_listener = TransformListener(self.tf_buffer, self)
        
        # 2. 加载路径数据
        self.cache_dir = Path.home() / ".cache" / "patient_calibration"
        self.declare_parameter("path_name", "default_path")
        path_name = self.get_parameter("path_name").value
        self.path_file = self.cache_dir / f"{path_name}.npy"
        try:
            self.local_path = np.load(str(self.path_file))
            self.get_logger().info(f"✅ 成功加载路径 ({self.path_file})，共 {len(self.local_path)} 个点")
        except:
            self.get_logger().error(f"❌ 未找到路径文件 ({self.path_file})！请先运行采样程序。")
            self.local_path = None

        # 3. MoveIt 2 搬运工：服务与 Action 客户端
        # 【服务】用于请求 MoveIt 计算 50 个点的平滑轨迹
        self.cartesian_client = self.create_client(GetCartesianPath, '/compute_cartesian_path')
        
        # 【Action】用于请求 MoveIt 执行计算好的轨迹
        self.execute_client = ActionClient(self, ExecuteTrajectory, '/execute_trajectory')

        # 等待 MoveIt 服务就绪
        while not self.cartesian_client.wait_for_service(timeout_sec=1.0):
            self.get_logger().info('正在等待 MoveIt 笛卡尔规划服务 (/compute_cartesian_path)...')

        # 4. 创建艾灸 Action Server
        self._action_server = ActionServer(
            self,
            Moxibustion,
            'moxibustion_task',
            execute_callback=self.execute_callback,
            goal_callback=self.goal_callback,
            cancel_callback=self.cancel_callback,
            callback_group=ReentrantCallbackGroup()
        )
        
        self.get_logger().info("🚀 实体臂艾灸执行服务器已就绪 (目标组: arm_1)")

    def goal_callback(self, goal_request):
        if self.local_path is None: return GoalResponse.REJECT
        return GoalResponse.ACCEPT

    def cancel_callback(self, goal_handle):
        self.get_logger().warn("🛑 收到中断请求！正在尝试停止机械臂...")
        # 实际操作中，这里可以进一步调用 move_group 的 stop 接口
        return CancelResponse.ACCEPT

    async def execute_callback(self, goal_handle):
        """核心往返执行逻辑"""
        result = Moxibustion.Result()
        
        # 准备数据
        forward_pts = self.local_path
        backward_pts = self.local_path[::-1] # 包含端点的倒序
        
        repeat_times = goal_handle.request.repeat_times

        for i in range(repeat_times):
            self.get_logger().info(f"--- 🔄 开始第 {i+1}/{repeat_times} 次往返循环 ---")
            
            # --- 步骤 A: 去程 (C->E) ---
            speed_scale = goal_handle.request.speed_scale

            if not await self.run_path_segment(forward_pts, goal_handle, "去程", speed_scale):
                result.success = False
                result.message = "去程执行失败或被中断"
                return result

            # --- 步骤 B: 回程 (E->C) ---
            if not await self.run_path_segment(backward_pts, goal_handle, "回程", speed_scale):
                result.success = False
                result.message = "回程执行失败或被中断"
                return result

        goal_handle.succeed()
        result.success = True
        result.message = "完成所有往返艾灸任务"
        return result

    async def run_path_segment(self, pts, goal_handle, label, speed_scale=1.0):
        """整体规划并执行一段轨迹"""

        # 1. 转换坐标并生成 Waypoints (50个 Pose)
        waypoints = self.prepare_waypoints(pts)
        if not waypoints:
            return False

        # 诊断：打印首尾 waypoint 在 base_link 下的坐标和姿态
        wp0 = waypoints[0]
        wpN = waypoints[-1]
        self.get_logger().info(
            f"{label} waypoints[{len(waypoints)}]: "
            f"起点=({wp0.position.x:.3f},{wp0.position.y:.3f},{wp0.position.z:.3f}) "
            f"姿态=({wp0.orientation.x:.3f},{wp0.orientation.y:.3f},{wp0.orientation.z:.3f},{wp0.orientation.w:.3f}) | "
            f"终点=({wpN.position.x:.3f},{wpN.position.y:.3f},{wpN.position.z:.3f}) "
            f"姿态=({wpN.orientation.x:.3f},{wpN.orientation.y:.3f},{wpN.orientation.z:.3f},{wpN.orientation.w:.3f})"
        )

        # 2. 构造 MoveIt 笛卡尔路径规划请求
        req = GetCartesianPath.Request()
        req.header.frame_id = 'base_link'
        req.header.stamp = self.get_clock().now().to_msg()
        req.waypoints = waypoints
        req.max_step = max(0.002, 0.01 * speed_scale)
        req.jump_threshold = 0.0   # 先禁用跳变检测，排查是否是它截断了路径
        req.group_name = 'arm_1'

        self.get_logger().info(f"正在请求 MoveIt 计算 {label} 轨迹 (speed_scale={speed_scale:.2f})...")

        # 3. 发送异步请求并等待规划结果
        future = self.cartesian_client.call_async(req)
        response = await future

        if response.fraction < 0.5:
            self.get_logger().error(
                f"❌ {label} 规划失败！仅能完成 {response.fraction*100:.1f}% 的路径。"
                f"可能原因: 部分 waypoints 超出工作空间或姿态不可达。"
                f"请检查上方 waypoints 坐标是否合理，或调整采样点 C/D/E 位置。"
            )
            # 即使规划不完整，也尝试执行已完成部分（如果 >= 30%）
            if response.fraction < 0.3:
                return False
            self.get_logger().warn(f"⚠️ 尝试执行已规划的 {response.fraction*100:.1f}% 路径...")

        self.get_logger().info(f"✅ {label} 规划完成 ({response.fraction*100:.1f}%)，准备执行...")

        # 4. 检查是否在规划期间被取消
        if goal_handle.is_cancel_requested:
            goal_handle.canceled()
            return False

        # 5. 构造执行 Goal (ExecuteTrajectory)
        exec_goal = ExecuteTrajectory.Goal()
        exec_goal.trajectory = response.solution
        jt = response.solution.joint_trajectory
        if jt.points:
            traj_dur = jt.points[-1].time_from_start
            self.get_logger().info(
                f"轨迹 {label}: {len(jt.points)} 个关节路径点, "
                f"理论时长 {traj_dur.sec + traj_dur.nanosec*1e-9:.1f}s"
            )

        # 6. 发送执行请求并等待物理运动完成
        send_goal_future = self.execute_client.send_goal_async(exec_goal)
        goal_handle_exec = await send_goal_future

        if not goal_handle_exec.accepted:
            self.get_logger().error(f"❌ MoveIt 拒绝了执行请求")
            return False

        self.get_logger().info(f"🦾 机械臂开始运行 {label}...")

        get_result_future = goal_handle_exec.get_result_async()
        exec_res = await get_result_future

        if exec_res.result.error_code.val == 1:
            self.get_logger().info(f"✨ {label} 执行完毕")
            return True
        elif exec_res.result.error_code.val == -4:
            self.get_logger().error(
                f"❌ {label} 控制器跟踪失败 (CONTROL_FAILED)。"
                f"建议: 1) 降低 speed_scale 2) 检查路径点是否在工作空间内"
            )
            return False
        elif exec_res.result.error_code.val == -6:
            self.get_logger().warn(f"⚠️ {label} 执行超时 (TIMED_OUT)，尝试继续...")
            return True
        else:
            self.get_logger().error(f"❌ {label} 执行出错，错误码: {exec_res.result.error_code.val}")
            return False

    def prepare_waypoints(self, local_pts):
        """将局部坐标和姿态从 patient_frame 转换到 base_link"""
        waypoints = []
        try:
            trans = self.tf_buffer.lookup_transform('base_link', 'patient_frame', rclpy.time.Time())
            # 提取 TF 变换中的旋转四元数
            tr_q = trans.transform.rotation
            tf_rot = [tr_q.x, tr_q.y, tr_q.z, tr_q.w]

            # 患者坐标系下期望的工具姿态：绕 X 轴转 180°，使工具 Z 指向 -Z（垂直向下）
            local_rot = tf_transformations.quaternion_about_axis(math.pi, (1, 0, 0))

            # 将局部姿态旋转到 base_link 下: base_rot = tf_rot * local_rot
            base_rot = tf_transformations.quaternion_multiply(tf_rot, local_rot)

            for pt in local_pts:
                p = PointStamped()
                p.header.frame_id = 'patient_frame'
                p.point.x, p.point.y, p.point.z = pt[0], pt[1], pt[2]
                p_in_base = do_transform_point(p, trans)

                pose = Pose()
                pose.position = p_in_base.point
                pose.orientation.x = base_rot[0]
                pose.orientation.y = base_rot[1]
                pose.orientation.z = base_rot[2]
                pose.orientation.w = base_rot[3]
                waypoints.append(pose)
        except Exception as e:
            self.get_logger().error(f"坐标转换失败: {e}")
            return []
        return waypoints

def main():
    rclpy.init()
    server = MoxibustionRealRobotServer()
    # 使用多线程执行器以支持并发取消
    executor = MultiThreadedExecutor()
    rclpy.spin(server, executor=executor)
    rclpy.shutdown()

if __name__ == '__main__':
    main()