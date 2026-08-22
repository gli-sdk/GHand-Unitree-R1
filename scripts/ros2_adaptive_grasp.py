#!/usr/bin/env python3


import math
import time
from typing import Optional

import rclpy
from rclpy.node import Node
from sensor_msgs.msg import JointState
from hand_msgs.msg import TactileData
from trajectory_msgs.msg import JointTrajectory, JointTrajectoryPoint


OBJECT_PRE_GRASP: dict[str, dict[str, float]] = {
    "pen": {"index_mcp": 46, "index_pip": 52, "thumb_mcp": 13, "thumb_tmc_fe": 22, "thumb_tmc_aa": 74},
    "orange": {"index_mcp": 44, "index_pip": 21, "middle_mcp": 32, "middle_pip": 22,
               "ring_mcp": 47, "ring_pip": 19, "thumb_mcp": 5, "thumb_tmc_fe": 20,
               "thumb_tmc_aa": 80, "thumb_tmc_ps": 11},
    "balloon": {"index_mcp": 25, "index_pip": 25, "thumb_mcp": 5, "thumb_tmc_fe": 3, "thumb_tmc_aa": 80},
    "smooth_ball": {"index_mcp": 53, "index_pip": 26, "ff_mcp_aa": 8, "middle_mcp": 59,
                    "middle_pip": 20, "thumb_mcp": 7, "thumb_tmc_fe": 1, "thumb_tmc_aa": 90},
    "mineral_water_bottle_500ml": {"index_mcp": 35, "index_pip": 45, "middle_mcp": 40,
                                   "middle_pip": 40, "ring_mcp": 40, "ring_pip": 40,
                                   "little_mcp": 35, "little_pip": 35, "thumb_mcp": 20,
                                   "thumb_tmc_fe": 15, "thumb_tmc_aa": 80, "thumb_tmc_ps": 4},
    "cyclinder_piece": {"index_mcp": 38, "index_pip": 28, "middle_mcp": 32, "middle_pip": 32,
                        "ring_mcp": 32, "ring_pip": 36, "little_mcp": 29, "little_pip": 29,
                        "thumb_mcp": 8, "thumb_tmc_fe": 8, "thumb_tmc_aa": 70, "thumb_tmc_ps": 25},
}


POSITION_JOINTS = [
    "thumb_mcp", "thumb_tmc_fe", "thumb_tmc_aa", "thumb_tmc_ps",
    "index_pip", "index_mcp", "index_mcp_aa",
    "middle_pip", "middle_mcp",
    "ring_pip", "ring_mcp",
    "little_pip", "little_mcp",
]


JOINT_TO_CMD_IDX = {name: i for i, name in enumerate(POSITION_JOINTS)}


FINGER_GROUPS = [
    (["index_pip", "index_mcp"], "食指"),
    (["middle_pip", "middle_mcp"], "中指"),
    (["ring_pip", "ring_mcp"], "无名指"),
    (["little_pip", "little_mcp"], "小指"),
]


MAX_CLOSE_DEG = {
    "index_pip": 60, "index_mcp": 55,
    "middle_pip": 50, "middle_mcp": 50,
    "ring_pip": 50, "ring_mcp": 50,
    "little_pip": 42, "little_mcp": 42,
    "thumb_mcp": 34, "thumb_tmc_fe": 23, "thumb_tmc_aa": 58, "thumb_tmc_ps": 31.5,
}


TACTILE_FINGER_ORDER = ["thumb", "index", "middle", "ring", "little"]


class Ros2HandController:


    def __init__(self):
        if not rclpy.ok():
            rclpy.init()
        self._node = Node("adaptive_grasp_node")
        self._executor = rclpy.executors.SingleThreadedExecutor()
        self._executor.add_node(self._node)
        self._joint_state: Optional[JointState] = None
        self._tactile_data: Optional[TactileData] = None
        self._joint_sub = self._node.create_subscription(
            JointState, "/joint_states", self._on_joint_state, 10)
        self._tactile_sub = self._node.create_subscription(
            TactileData, "/tactile_data", self._on_tactile_data, 10)
        self._cmd_pub = self._node.create_publisher(
            JointTrajectory, "/joint_trajectory_controller/joint_trajectory", 10)
        self._cmd_joints = [
            "thumb_mcp", "thumb_tmc_fe", "thumb_tmc_aa", "thumb_tmc_ps",
            "index_pip", "index_mcp", "index_mcp_aa",
            "middle_pip", "middle_mcp",
            "ring_pip", "ring_mcp",
            "little_pip", "little_mcp",
        ]
        self._thumb_joints = {"thumb_mcp", "thumb_tmc_fe", "thumb_tmc_aa", "thumb_tmc_ps"}

    def _on_joint_state(self, msg: JointState):
        self._joint_state = msg

    def _on_tactile_data(self, msg: TactileData):
        self._tactile_data = msg

    def _spin_once(self, timeout_s: float = 0.05):

        self._executor.spin_once(timeout_sec=timeout_s)

    def _get_joint_angles_deg(self) -> dict[str, float]:

        self._spin_once(0.02)
        if self._joint_state is None:
            return {}
        return dict(zip(self._joint_state.name,
                        [math.degrees(p) for p in self._joint_state.position]))

    def _get_tactile_forces(self) -> dict[int, float]:

        self._spin_once(0.02)
        if self._tactile_data is None:
            return {}

        rf = self._tactile_data.resultant_force
        if rf:
            max_f = 0.0
            max_i = -1
            for i in range(min(5, len(rf) // 3)):
                offset = i * 3
                if offset + 2 < len(rf):
                    f = abs(rf[offset]) + abs(rf[offset + 1]) + abs(rf[offset + 2])
                    if f > max_f:
                        max_f = f
                        max_i = i
            if max_f > 0.5:
                return {max_i: max_f}

        df = self._tactile_data.distributed_force
        if df:
            max_val = max(abs(v) for v in df) if df else 0.0
            if max_val > 0.3:
                return {-1: max_val}
        return {}

    def _send_position_command(self, targets_deg: dict[str, float],
                               time_s: float = 0.5):

        traj = JointTrajectory()
        traj.joint_names = list(self._cmd_joints)
        pt = JointTrajectoryPoint()
        pt.positions = [math.radians(float(targets_deg.get(name, 0.0)))
                        for name in self._cmd_joints]
        pt.time_from_start.sec = int(time_s)
        pt.time_from_start.nanosec = int((time_s % 1) * 1e9)
        traj.points = [pt]
        for _ in range(2):
            self._cmd_pub.publish(traj)
            self._spin_once(0.03)
            time.sleep(0.02)

    def do_adaptive_grasp(self, object_name: str = "mineral_water_bottle_500ml",
                          hold_time_s: float = 5.0) -> bool:

        pre_grasp_deg = dict(OBJECT_PRE_GRASP.get(object_name, {}))
        if not pre_grasp_deg:
            print(f"[ROS2] Unknown object: {object_name}, using defaults")
            pre_grasp_deg = OBJECT_PRE_GRASP.get("mineral_water_bottle_500ml", {})

        print(f"[ROS2] 预设: {object_name}: "
              + ", ".join(f"{k}={v:.0f}°" for k, v in sorted(pre_grasp_deg.items())))


        print("[ROS2] Phase 0: 张开手...")
        self._send_position_command({k: 0.0 for k in self._cmd_joints})
        time.sleep(1.5)


        pre_grasp_cmd = {k: pre_grasp_deg.get(k, 0.0) for k in self._cmd_joints}
        for tj in self._thumb_joints:
            pre_grasp_cmd[tj] = 0.0
        pg_detail = ", ".join(f"{k}={v:.0f}°" for k, v in sorted(pre_grasp_cmd.items()) if v > 0)
        print(f"[ROS2] Phase 1: 预抓取 [{pg_detail}]")
        self._send_position_command(pre_grasp_cmd, time_s=1.5)
        time.sleep(2.0)


        print("[ROS2] 四指增量闭合(力控)...")
        current = dict(pre_grasp_deg)
        fingers_stuck = set()
        prev_angles: dict[int, float] = {}
        stuck_count: dict[int, int] = {}
        finger_contact: dict[int, float] = {}
        finger_baseline: dict[int, float] = {}

        STEP_DEG = 1.0
        MAX_STEPS = 60
        FORCE_SOFT_N = 3.0
        FORCE_HOLD_N = 8.0
        FORCE_STOP_CONTACTS = 2


        baseline_forces = self._get_tactile_forces()
        if baseline_forces:
            finger_baseline = dict(baseline_forces)
            bl = ", ".join(f"F{i}={finger_baseline[i]:.1f}N" for i in sorted(finger_baseline))
            print(f"[ROS2] 触觉基线: [{bl}]")

        for step in range(MAX_STEPS):

            angles_deg = self._get_joint_angles_deg()


            forces = self._get_tactile_forces()
            total_force = 0.0
            for fid, f in forces.items():
                f -= finger_baseline.get(fid, 0.0)
                if f > 0.5:
                    finger_contact[fid] = max(finger_contact.get(fid, 0.0), f)
                    total_force += f


            if total_force > FORCE_SOFT_N:
                ratio = min(1.0, (total_force - FORCE_SOFT_N) / (FORCE_HOLD_N - FORCE_SOFT_N))
                step_deg = max(0.2, STEP_DEG * (1.0 - ratio * 0.8))
                step_sleep = 0.06 + ratio * 0.10
            else:
                ratio = 0.0
                step_deg = STEP_DEG
                step_sleep = 0.06


            num_contacts = sum(1 for f in finger_contact.values() if f > 0.5)
            if total_force >= FORCE_HOLD_N and num_contacts >= FORCE_STOP_CONTACTS:
                print(f"[ROS2]   力控停止! force={total_force:.1f}N, contacts={num_contacts}指")
                break


            for fid, (names, label) in enumerate(FINGER_GROUPS):
                if fid in fingers_stuck:
                    continue
                cur_sum = sum(angles_deg.get(n, -1) for n in names)
                prev_sum = prev_angles.get(fid, -999)
                if abs(cur_sum - prev_sum) < 1.5 and prev_sum > 0:
                    stuck_count[fid] = stuck_count.get(fid, 0) + 1
                    if stuck_count[fid] >= 3:
                        fingers_stuck.add(fid)
                        print(f"[ROS2]   {label} 堵转")
                else:
                    stuck_count[fid] = 0
                prev_angles[fid] = cur_sum

            if len(fingers_stuck) >= 4:
                break


            any_moved = False
            for fid, (names, _) in enumerate(FINGER_GROUPS):
                if fid in fingers_stuck:
                    continue
                for name in names:
                    cur = current.get(name, 0)
                    max_d = MAX_CLOSE_DEG.get(name, 85)
                    if cur + step_deg <= max_d:
                        current[name] = cur + step_deg
                        any_moved = True
            if not any_moved:
                break


            cmd = dict(current)
            for tj in self._thumb_joints:
                cmd[tj] = 0.0
            self._send_position_command(cmd, time_s=0.1)
            if step % 10 == 0:
                cf = len(finger_contact)
                print(f"[ROS2]   step {step}: stuck={len(fingers_stuck)}/4, "
                      f"force={total_force:.1f}N, step={step_deg:.1f}°")
            time.sleep(step_sleep)


        fsum = ", ".join(f"F{k}={v:.1f}N" for k, v in sorted(finger_contact.items()))
        print(f"[ROS2] 闭合完成: stuck={len(fingers_stuck)}/4, 触觉: [{fsum or '无'}]")

        angles_now = self._get_joint_angles_deg()
        near_max_count = 0
        for _, (names, _) in enumerate(FINGER_GROUPS):
            for name in names:
                actual = angles_now.get(name, -1)
                max_d = MAX_CLOSE_DEG.get(name, 85)
                if actual > 0 and actual >= max_d - 5:
                    near_max_count += 1
                    break


        has_contact = any(k >= 0 and v > 0.5 for k, v in finger_contact.items())
        has_distributed = -1 in finger_contact
        if has_contact or has_distributed:
            pass

        elif near_max_count >= 3:
            print(f"[ROS2] ⚠ 空抓(角度): {near_max_count}/4指到限位, 触觉=0")
            self._send_position_command({k: 0.0 for k in self._cmd_joints})
            return False

        elif len(fingers_stuck) > 0:
            print(f"[ROS2]   {near_max_count}/4指到限位, 有堵转 → 抓到物体")
        else:
            print("[ROS2] ⚠ 空抓: 无堵转无触觉")
            self._send_position_command({k: 0.0 for k in self._cmd_joints})
            return False


        print(f"[ROS2] ✓ 抓取成功")
        self._send_position_command(current)

        if hold_time_s < 60:
            print(f"[ROS2] 保持 {hold_time_s:.0f}s...")
            time.sleep(hold_time_s)
            self._send_position_command({k: 0.0 for k in self._cmd_joints})
            print("[ROS2] 已释放")

        return True

    def open_hand(self):

        self._send_position_command({k: 0.0 for k in self._cmd_joints})

    def close(self):
        self._node.destroy_node()


def main():
    ctrl = Ros2HandController()
    try:
        ok = ctrl.do_adaptive_grasp("mineral_water_bottle_500ml", hold_time_s=5.0)
        print(f"Result: {'success' if ok else 'empty grasp'}")
        time.sleep(1.0)
    finally:
        ctrl.close()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

