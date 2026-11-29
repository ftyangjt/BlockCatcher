#!/usr/bin/env python3
"""
GLIM 里程计打点程序 (交互式 YAML 记录)
========================================
功能:
  1. 订阅 GLIM 里程计位姿话题 /glim_ros/pose_corrected
  2. 等待用户在终端输入 "yes" 后记录当前点的坐标和位姿
  3. 所有打点数据保存为 YAML 格式文件

输出目录: 默认保存在脚本所在目录的 points/ 下

用法:
  python3 glim_waypoint_recorder.py --output /path/to/output

交互命令 (在终端输入):
  yes / y     记录当前位姿为一个路径点
  list / l    列出所有已记录的点
  save / s    手动保存到 YAML 文件
  status      查看当前最新位姿
  undo / u    删除最后一个记录点
  clear       清空所有记录点
  help / h    显示帮助
  quit / q    退出程序 (自动保存)
"""

import argparse
import os
import sys
import threading
import time
from datetime import datetime
from typing import Optional

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node
import yaml


class WaypointRecorderNode(Node):
    """里程计打点节点"""

    def __init__(self, output_dir: str, pose_topic: str):
        super().__init__('glim_waypoint_recorder')

        self.output_dir = output_dir
        os.makedirs(output_dir, exist_ok=True)

        # 当前最新位姿
        self.latest_pose: Optional[dict] = None
        self.latest_pose_time: float = 0.0
        self.lock = threading.Lock()

        # 已记录的打点列表
        self.waypoints: list = []

        # 打点计数器
        self.point_counter: int = 0

        # 订阅 GLIM 位姿
        self.subscription = self.create_subscription(
            PoseStamped,
            pose_topic,
            self.pose_callback,
            10,
        )

        self.get_logger().info("=" * 50)
        self.get_logger().info("  GLIM 里程计打点程序")
        self.get_logger().info("=" * 50)
        self.get_logger().info(f"  订阅话题: {pose_topic}")
        self.get_logger().info(f"  输出目录: {output_dir}")
        self.get_logger().info("")
        self.get_logger().info("  交互命令:")
        self.get_logger().info("    yes / y     -> 记录当前位姿")
        self.get_logger().info("    list / l    -> 列出已记录的点")
        self.get_logger().info("    save / s    -> 手动保存")
        self.get_logger().info("    status      -> 查看最新位姿")
        self.get_logger().info("    undo / u    -> 删除最后一个点")
        self.get_logger().info("    clear       -> 清空所有记录点")
        self.get_logger().info("    help / h    -> 显示帮助")
        self.get_logger().info("    quit / q    -> 退出并保存")
        self.get_logger().info("=" * 50)
        self.get_logger().info("  等待 GLIM 位姿数据...")

    def pose_callback(self, msg: PoseStamped):
        """接收位姿回调"""
        with self.lock:
            self.latest_pose = {
                "position": {
                    "x": msg.pose.position.x,
                    "y": msg.pose.position.y,
                    "z": msg.pose.position.z,
                },
                "orientation": {
                    "x": msg.pose.orientation.x,
                    "y": msg.pose.orientation.y,
                    "z": msg.pose.orientation.z,
                    "w": msg.pose.orientation.w,
                },
                "frame_id": msg.header.frame_id,
            }
            self.latest_pose_time = time.time()

    def record_waypoint(self, label: Optional[str] = None) -> bool:
        """记录当前位姿为一个打点"""
        with self.lock:
            if self.latest_pose is None:
                self.get_logger().error("暂无位姿数据, 无法记录!")
                return False

            self.point_counter += 1
            timestamp = datetime.now().strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]

            waypoint = {
                "id": self.point_counter,
                "timestamp": timestamp,
                "label": label or f"point_{self.point_counter}",
                "frame_id": self.latest_pose["frame_id"],
                "position": {
                    "x": round(self.latest_pose["position"]["x"], 6),
                    "y": round(self.latest_pose["position"]["y"], 6),
                    "z": round(self.latest_pose["position"]["z"], 6),
                },
                "orientation": {
                    "x": round(self.latest_pose["orientation"]["x"], 6),
                    "y": round(self.latest_pose["orientation"]["y"], 6),
                    "z": round(self.latest_pose["orientation"]["z"], 6),
                    "w": round(self.latest_pose["orientation"]["w"], 6),
                },
            }
            self.waypoints.append(waypoint)

        pos = waypoint["position"]
        self.get_logger().info(
            f"\u2705 已记录 #{waypoint['id']}: "
            f"({pos['x']:.4f}, {pos['y']:.4f}, {pos['z']:.4f})"
        )
        if label:
            self.get_logger().info(f"   标签: {label}")
        return True

    def undo_last(self) -> bool:
        """删除最后一个记录点"""
        with self.lock:
            if not self.waypoints:
                self.get_logger().info("没有可删除的记录点")
                return False
            removed = self.waypoints.pop()
            self.point_counter -= 1
            self.get_logger().info(f"已删除 #{removed['id']}: {removed['label']}")
            return True

    def clear_all(self) -> bool:
        """清空所有记录点"""
        with self.lock:
            count = len(self.waypoints)
            self.waypoints.clear()
            self.point_counter = 0
            self.get_logger().info(f"已清空全部 {count} 个记录点")
            return True

    def list_waypoints(self):
        """列出所有已记录的点"""
        with self.lock:
            if not self.waypoints:
                self.get_logger().info("(暂无记录点)")
                return

            self.get_logger().info("=" * 65)
            self.get_logger().info(f"{'ID':<5} {'标签':<20} {'X':>10} {'Y':>10} {'Z':>10}")
            self.get_logger().info("-" * 65)
            for wp in self.waypoints:
                p = wp["position"]
                label = wp.get("label", "")[:20]
                self.get_logger().info(
                    f"{wp['id']:<5} {label:<20} {p['x']:>10.4f} {p['y']:>10.4f} {p['z']:>10.4f}"
                )
            self.get_logger().info("=" * 65)
            self.get_logger().info(f"共 {len(self.waypoints)} 个点")

    def show_status(self):
        """显示最新位姿"""
        with self.lock:
            if self.latest_pose is None:
                self.get_logger().info("暂无位姿数据 (等待中...)")
                return

            age = time.time() - self.latest_pose_time
            p = self.latest_pose["position"]
            o = self.latest_pose["orientation"]
            self.get_logger().info(
                f"[最新位姿]  ({age:.1f}s 前)\n"
                f"  位置:     x={p['x']:.4f}, y={p['y']:.4f}, z={p['z']:.4f}\n"
                f"  四元数:   x={o['x']:.4f}, y={o['y']:.4f}, z={o['z']:.4f}, w={o['w']:.4f}\n"
                f"  坐标系:   {self.latest_pose['frame_id']}\n"
                f"  已记录:   {len(self.waypoints)} 个点"
            )

    def save_to_yaml(self, filename: Optional[str] = None) -> str:
        """保存打点数据到 YAML 文件"""
        with self.lock:
            if filename is None:
                timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
                filename = f"waypoints_{timestamp}.yaml"

            filepath = os.path.join(self.output_dir, filename)

            data = {
                "meta": {
                    "created": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
                    "total_points": len(self.waypoints),
                    "ros_topic": self.subscription.topic_name if hasattr(self.subscription, 'topic_name') else "N/A",
                },
                "waypoints": self.waypoints,
            }

            with open(filepath, "w", encoding="utf-8") as f:
                yaml.dump(data, f, allow_unicode=True, default_flow_style=False, sort_keys=False)

            self.get_logger().info(f"\U0001f4be 已保存 {len(self.waypoints)} 个点到: {filepath}")
            return filepath


# ============================================================
#  交互式终端输入处理
# ============================================================
def interactive_loop(node: WaypointRecorderNode):
    """在独立线程中处理终端交互输入"""
    print("\n" + "=" * 50)
    print("  终端交互已就绪")
    print("  输入 'yes' 记录位姿, 'help' 查看所有命令")
    print("=" * 50 + "\n")

    while rclpy.ok():
        try:
            user_input = input(">> ").strip().lower()
        except (EOFError, KeyboardInterrupt):
            break

        if not user_input:
            continue

        # ---- 记录打点 ----
        if user_input in ("yes", "y"):
            node.record_waypoint()

        # ---- 列出所有点 ----
        elif user_input in ("list", "l"):
            node.list_waypoints()

        # ---- 手动保存 ----
        elif user_input in ("save", "s"):
            node.save_to_yaml()

        # ---- 查看状态 ----
        elif user_input == "status":
            node.show_status()

        # ---- 撤销 ----
        elif user_input in ("undo", "u"):
            node.undo_last()

        # ---- 清空 ----
        elif user_input == "clear":
            confirm = input("确认清空所有记录点? (输入 yes 确认): ").strip().lower()
            if confirm == "yes":
                node.clear_all()
            else:
                print("  已取消")

        # ---- 带标签的记录: label <标签名> ----
        elif user_input.startswith("label "):
            label = user_input[6:].strip()
            if label:
                node.record_waypoint(label)
            else:
                print("  用法: label <标签名>")

        # ---- 帮助 ----
        elif user_input in ("help", "h"):
            print("""
  可用命令:
    yes / y           记录当前位姿
    list / l          列出所有已记录的点
    save / s          手动保存到 YAML
    status            查看最新位姿
    label <名称>      以指定标签记录位姿
    undo / u          删除最后一个记录点
    clear             清空所有记录点
    help / h          显示此帮助
    quit / q          退出并自动保存
            """)

        # ---- 退出 ----
        elif user_input in ("quit", "q", "exit"):
            break

        else:
            print(f"  未知命令: '{user_input}', 输入 'help' 查看可用命令")


# ============================================================
#  主函数
# ============================================================
def main():
    # 默认输出到脚本所在目录下的 points/
    script_dir = os.path.dirname(os.path.abspath(__file__))

    parser = argparse.ArgumentParser(description="GLIM 里程计打点程序")
    parser.add_argument("--output", "-o", default=os.path.join(script_dir, "points"),
                        help=f"输出目录 (默认: {os.path.join(script_dir, 'points')})")
    parser.add_argument("--pose-topic", default="/glim_ros/pose_corrected",
                        help="GLIM 位姿话题 (默认: /glim_ros/pose_corrected)")
    parser.add_argument("--output-file", default=None,
                        help="指定输出 YAML 文件名 (默认: waypoints_<时间戳>.yaml)")
    args = parser.parse_args()

    rclpy.init(args=sys.argv)
    node = WaypointRecorderNode(output_dir=args.output, pose_topic=args.pose_topic)

    # 在独立线程中运行交互式终端输入
    input_thread = threading.Thread(target=interactive_loop, args=(node,), daemon=True)
    input_thread.start()

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n[打点] 收到中断信号, 正在退出...")
    finally:
        # 自动保存
        save_path = node.save_to_yaml(args.output_file)
        print(f"\n[打点] 数据已保存至: {save_path}")
        print(f"[打点] 共记录 {len(node.waypoints)} 个点")
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
        print("[打点] 已退出")


if __name__ == "__main__":
    main()
