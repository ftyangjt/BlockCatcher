#!/usr/bin/env python3
"""
GLIM 里程计监控程序
====================
功能:
  1. 订阅 GLIM 里程计位姿话题 /glim_ros/pose_corrected
  2. 使用卡尔曼滤波估计位置和速度状态
  3. 基于滑动窗口检测异常 (位置跳变、速度突变、协方差异常)
  4. 记录异常事件到 CSV 文件
  5. 实时绘制并保存轨迹图

输出目录: 默认保存在脚本所在目录的 path/ 下
用法:
  python3 glim_odom_monitor.py --output /path/to/output
"""

import argparse
import csv
import os
import sys
import time
from collections import deque
from datetime import datetime
from typing import Optional, Tuple

import numpy as np
import rclpy
from geometry_msgs.msg import PoseStamped
from rclpy.node import Node


# ============================================================
#  简单的 6 状态卡尔曼滤波器 (x, y, z, vx, vy, vz)
#  恒定速度模型
# ============================================================
class KalmanFilter6D:
    """6维卡尔曼滤波器: 状态 [x, y, z, vx, vy, vz], 观测 [x, y, z]"""

    def __init__(self, dt: float = 0.1, process_noise: float = 0.01, measurement_noise: float = 0.1):
        self.dt = dt
        self.k = 6  # 状态维度
        self.m = 3  # 观测维度

        # 状态向量 [x, y, z, vx, vy, vz]
        self.x = np.zeros((self.k, 1))

        # 状态协方差矩阵
        self.P = np.eye(self.k) * 0.5

        # 状态转移矩阵 (恒定速度模型)
        self.F = np.eye(self.k)
        self.F[0, 3] = dt
        self.F[1, 4] = dt
        self.F[2, 5] = dt

        # 观测矩阵 (只观测位置)
        self.H = np.zeros((self.m, self.k))
        self.H[0, 0] = 1.0
        self.H[1, 1] = 1.0
        self.H[2, 2] = 1.0

        # 过程噪声协方差
        self.Q = np.eye(self.k) * process_noise
        # 加速度对速度的影响更大
        self.Q[3, 3] = process_noise * 2.0
        self.Q[4, 4] = process_noise * 2.0
        self.Q[5, 5] = process_noise * 2.0

        # 测量噪声协方差
        self.R = np.eye(self.m) * measurement_noise

        self.initialized = False

    def predict(self, dt: Optional[float] = None) -> None:
        """预测步骤"""
        if dt is not None:
            self.F[0, 3] = dt
            self.F[1, 4] = dt
            self.F[2, 5] = dt

        self.x = self.F @ self.x
        self.P = self.F @ self.P @ self.F.T + self.Q

    def update(self, z: np.ndarray) -> Tuple[float, float]:
        """更新步骤. z = [x, y, z]^T.  返回 (innovation_norm, position_residual)"""
        z = z.reshape((self.m, 1))
        y = z - self.H @ self.x                          # 新息 (innovation)
        S = self.H @ self.P @ self.H.T + self.R           # 新息协方差
        K = self.P @ self.H.T @ np.linalg.inv(S)          # 卡尔曼增益

        self.x = self.x + K @ y
        self.P = (np.eye(self.k) - K @ self.H) @ self.P

        innovation_norm = float(np.linalg.norm(y))
        position_residual = float(np.linalg.norm(y[:3]))
        return innovation_norm, position_residual

    def get_state(self) -> np.ndarray:
        """返回当前状态 [x, y, z, vx, vy, vz]"""
        return self.x.flatten()

    def get_position(self) -> np.ndarray:
        """返回位置 [x, y, z]"""
        return self.x[:3].flatten()

    def get_velocity(self) -> np.ndarray:
        """返回速度 [vx, vy, vz]"""
        return self.x[3:].flatten()

    def get_covariance_diag(self) -> np.ndarray:
        """返回状态协方差对角线"""
        return np.diag(self.P)


# ============================================================
#  滑动窗口异常检测器
# ============================================================
class SlidingWindowAnomalyDetector:
    """基于滑动窗口的多维度异常检测"""

    def __init__(
        self,
        window_size: int = 50,
        position_jump_threshold: float = 0.5,     # 位置跳变阈值 (m)
        velocity_outlier_threshold: float = 2.0,   # 速度异常阈值 (m/s)
        innovation_threshold: float = 1.0,          # 新息阈值
        covariance_warn_threshold: float = 0.5,     # 协方差告警阈值
    ):
        self.window_size = window_size
        self.position_jump_threshold = position_jump_threshold
        self.velocity_outlier_threshold = velocity_outlier_threshold
        self.innovation_threshold = innovation_threshold
        self.covariance_warn_threshold = covariance_warn_threshold

        self.positions: deque = deque(maxlen=window_size)      # (x, y, z)
        self.velocities: deque = deque(maxlen=window_size)     # (vx, vy, vz)
        self.timestamps: deque = deque(maxlen=window_size)     # 时间戳

    def add_sample(self, position: np.ndarray, velocity: np.ndarray, timestamp: float) -> dict:
        """添加样本并检测异常. 返回异常信息字典"""
        anomalies = {"anomaly": False, "reasons": []}

        # ---- 1. 位置跳变检测 (与前一点比较) ----
        if len(self.positions) > 0:
            last_pos = np.array(self.positions[-1])
            dist = float(np.linalg.norm(position - last_pos))

            # 如果窗口足够大，用统计方法
            if len(self.positions) >= 10:
                # 计算逐点位移的均值和标准差
                diffs = []
                for i in range(1, len(self.positions)):
                    diffs.append(float(np.linalg.norm(
                        np.array(self.positions[i]) - np.array(self.positions[i - 1])
                    )))
                mean_diff = np.mean(diffs)
                std_diff = np.std(diffs)

                # 如果当前位移超过均值 + 3*标准差，视为异常
                if std_diff > 1e-6 and dist > mean_diff + 3.0 * std_diff:
                    anomalies["anomaly"] = True
                    anomalies["reasons"].append(
                        f"位置跳变: {dist:.3f}m (均值={mean_diff:.3f}, std={std_diff:.3f})"
                    )
                elif dist > self.position_jump_threshold:
                    anomalies["anomaly"] = True
                    anomalies["reasons"].append(f"位置跳变: {dist:.3f}m > 阈值 {self.position_jump_threshold}m")
            else:
                # 窗口不够大时用绝对阈值
                if dist > self.position_jump_threshold:
                    anomalies["anomaly"] = True
                    anomalies["reasons"].append(f"位置跳变: {dist:.3f}m > 阈值 {self.position_jump_threshold}m")

        # ---- 2. 速度异常检测 ----
        speed = float(np.linalg.norm(velocity))
        if len(self.velocities) >= 10:
            speeds = [float(np.linalg.norm(v)) for v in self.velocities]
            mean_speed = np.mean(speeds)
            std_speed = np.std(speeds)
            if std_speed > 1e-6 and speed > mean_speed + 3.0 * std_speed:
                anomalies["anomaly"] = True
                anomalies["reasons"].append(
                    f"速度异常: {speed:.3f}m/s (均值={mean_speed:.3f}, std={std_speed:.3f})"
                )
            elif speed > self.velocity_outlier_threshold:
                anomalies["anomaly"] = True
                anomalies["reasons"].append(f"速度异常: {speed:.3f}m/s > 阈值 {self.velocity_outlier_threshold}m/s")

        # ---- 存储样本 ----
        self.positions.append(tuple(position.tolist()))
        self.velocities.append(tuple(velocity.tolist()))
        self.timestamps.append(timestamp)

        return anomalies

    def get_window_stats(self) -> dict:
        """获取滑动窗口统计信息"""
        if len(self.positions) < 2:
            return {"count": len(self.positions), "mean_speed": 0.0, "total_distance": 0.0}

        total_dist = 0.0
        speeds = []
        for i in range(1, len(self.positions)):
            dist = float(np.linalg.norm(
                np.array(self.positions[i]) - np.array(self.positions[i - 1])
            ))
            dt = self.timestamps[i] - self.timestamps[i - 1]
            total_dist += dist
            if dt > 0:
                speeds.append(dist / dt)

        return {
            "count": len(self.positions),
            "mean_speed": float(np.mean(speeds)) if speeds else 0.0,
            "max_speed": float(np.max(speeds)) if speeds else 0.0,
            "total_distance": total_dist,
        }


# ============================================================
#  ROS2 监控节点
# ============================================================
class GlimOdomMonitorNode(Node):
    """GLIM 里程计监控节点"""

    def __init__(self, output_dir: str, config: dict):
        super().__init__('glim_odom_monitor')

        self.output_dir = output_dir
        self.config = config
        os.makedirs(output_dir, exist_ok=True)

        # ---- 本次运行 ID (日期时间) ----
        self.run_id = datetime.now().strftime("%Y%m%d_%H%M%S")

        # ---- 卡尔曼滤波器 ----
        self.kf = KalmanFilter6D(
            dt=config.get("kf_dt", 0.1),
            process_noise=config.get("kf_process_noise", 0.01),
            measurement_noise=config.get("kf_measurement_noise", 0.1),
        )

        # ---- 滑动窗口异常检测 ----
        self.detector = SlidingWindowAnomalyDetector(
            window_size=config.get("window_size", 50),
            position_jump_threshold=config.get("position_jump_threshold", 0.5),
            velocity_outlier_threshold=config.get("velocity_outlier_threshold", 2.0),
            innovation_threshold=config.get("innovation_threshold", 1.0),
        )

        # ---- 数据存储 ----
        self.all_positions: list = []        # 全部位置 (用于绘图)
        self.all_timestamps: list = []
        self.anomaly_records: list = []      # 异常记录
        self.last_time = None

        # ---- CSV 文件 (日期命名，每次运行新建) ----
        csv_path = os.path.join(output_dir, f"odom_log_{self.run_id}.csv")
        anomaly_csv_path = os.path.join(output_dir, f"anomaly_log_{self.run_id}.csv")
        self.csv_file = open(csv_path, "w", newline="")
        self.csv_writer = csv.writer(self.csv_file)
        self.csv_writer.writerow([
            "timestamp", "time_s",
            "x", "y", "z",
            "vx", "vy", "vz",
            "kf_x", "kf_y", "kf_z",
            "kf_vx", "kf_vy", "kf_vz",
            "innovation_norm", "position_residual",
            "is_anomaly", "anomaly_reasons"
        ])

        self.anomaly_csv_file = open(anomaly_csv_path, "w", newline="")
        self.anomaly_csv_writer = csv.writer(self.anomaly_csv_file)
        self.anomaly_csv_writer.writerow([
            "timestamp", "time_s",
            "raw_x", "raw_y", "raw_z",
            "kf_x", "kf_y", "kf_z",
            "innovation_norm", "anomaly_reasons"
        ])

        # ---- ROS2 订阅 ----
        pose_topic = config.get("pose_topic", "/glim_ros/pose_corrected")
        self.subscription = self.create_subscription(
            PoseStamped,
            pose_topic,
            self.pose_callback,
            10,
        )

        # ---- 状态打印定时器 (1Hz) ----
        self.status_timer = self.create_timer(1.0, self.print_status)

        # ---- 轨迹图保存定时器 (每30秒) ----
        self.plot_timer = self.create_timer(30.0, self.save_trajectory_plot)

        self.get_logger().info("GLIM 里程计监控节点已启动")
        self.get_logger().info(f"  订阅话题: {pose_topic}")
        self.get_logger().info(f"  输出目录: {output_dir}")
        self.get_logger().info(f"  CSV 文件: {csv_path}")
        self.get_logger().info(f"  异常日志: {anomaly_csv_path}")
        self.get_logger().info("  按 Ctrl+C 停止并保存轨迹图")

    def pose_callback(self, msg: PoseStamped):
        """位姿回调"""
        now = time.time()
        if self.last_time is not None:
            dt = now - self.last_time
        else:
            dt = 0.1
        self.last_time = now

        # 提取位置
        raw_x = msg.pose.position.x
        raw_y = msg.pose.position.y
        raw_z = msg.pose.position.z
        z_meas = np.array([raw_x, raw_y, raw_z])

        # 卡尔曼滤波
        if not self.kf.initialized:
            self.kf.x[:3, 0] = z_meas
            self.kf.initialized = True
            innovation_norm = 0.0
            position_residual = 0.0
        else:
            self.kf.predict(dt)
            innovation_norm, position_residual = self.kf.update(z_meas)

        # 获取滤波后状态
        kf_position = self.kf.get_position()
        kf_velocity = self.kf.get_velocity()

        # 滑动窗口异常检测
        anomaly_info = self.detector.add_sample(kf_position, kf_velocity, now)

        # 卡尔曼滤波新息异常
        if innovation_norm > self.detector.innovation_threshold:
            anomaly_info["anomaly"] = True
            anomaly_info["reasons"].append(
                f"新息异常: {innovation_norm:.3f} > 阈值 {self.detector.innovation_threshold}"
            )

        # 协方差过大告警
        cov_diag = self.kf.get_covariance_diag()
        max_pos_cov = max(cov_diag[:3])
        if max_pos_cov > self.detector.covariance_warn_threshold:
            anomaly_info["anomaly"] = True
            anomaly_info["reasons"].append(f"协方差过大: max位置协方差={max_pos_cov:.3f}")

        # 存储数据
        timestamp_str = datetime.fromtimestamp(now).strftime("%Y-%m-%d %H:%M:%S.%f")[:-3]
        self.all_positions.append((kf_position[0], kf_position[1], kf_position[2]))
        self.all_timestamps.append(now)

        # 写入 CSV
        self.csv_writer.writerow([
            timestamp_str, f"{now:.3f}",
            f"{raw_x:.4f}", f"{raw_y:.4f}", f"{raw_z:.4f}",
            f"{kf_velocity[0]:.4f}", f"{kf_velocity[1]:.4f}", f"{kf_velocity[2]:.4f}",
            f"{kf_position[0]:.4f}", f"{kf_position[1]:.4f}", f"{kf_position[2]:.4f}",
            f"{kf_velocity[0]:.4f}", f"{kf_velocity[1]:.4f}", f"{kf_velocity[2]:.4f}",
            f"{innovation_norm:.4f}", f"{position_residual:.4f}",
            int(anomaly_info["anomaly"]), "; ".join(anomaly_info["reasons"])
        ])

        # 记录异常
        if anomaly_info["anomaly"]:
            self.anomaly_records.append({
                "timestamp": timestamp_str,
                "time_s": now,
                "raw_position": (raw_x, raw_y, raw_z),
                "kf_position": tuple(kf_position.tolist()),
                "innovation_norm": innovation_norm,
                "reasons": anomaly_info["reasons"],
            })
            self.anomaly_csv_writer.writerow([
                timestamp_str, f"{now:.3f}",
                f"{raw_x:.4f}", f"{raw_y:.4f}", f"{raw_z:.4f}",
                f"{kf_position[0]:.4f}", f"{kf_position[1]:.4f}", f"{kf_position[2]:.4f}",
                f"{innovation_norm:.4f}",
                "; ".join(anomaly_info["reasons"])
            ])
            self.get_logger().warn(
                f"[异常] {'; '.join(anomaly_info['reasons'])}"
            )

    def print_status(self):
        """定期打印状态"""
        stats = self.detector.get_window_stats()
        if stats["count"] > 0:
            anomalies_count = len(self.anomaly_records)
            self.get_logger().info(
                f"[状态] 样本: {stats['count']} | "
                f"平均速度: {stats['mean_speed']:.3f} m/s | "
                f"累计距离: {stats['total_distance']:.3f} m | "
                f"异常数: {anomalies_count}"
            )

    def save_trajectory_plot(self):
        """保存轨迹图"""
        if len(self.all_positions) < 5:
            self.get_logger().warn("样本数不足, 暂不绘图")
            return

        try:
            import matplotlib
            matplotlib.use("Agg")
            import matplotlib.pyplot as plt
        except ImportError:
            self.get_logger().warn("matplotlib 未安装, 无法绘制轨迹图")
            return

        fig, axes = plt.subplots(2, 2, figsize=(14, 10))
        fig.suptitle("GLIM Odometry Monitor — Trajectory & Analysis", fontsize=14)

        xs = [p[0] for p in self.all_positions]
        ys = [p[1] for p in self.all_positions]
        zs = [p[2] for p in self.all_positions]

        # 子图1: XY 平面轨迹
        ax1 = axes[0, 0]
        ax1.plot(xs, ys, "b-", linewidth=0.8, alpha=0.7, label="XY trajectory")
        ax1.scatter(xs[0], ys[0], c="green", s=80, marker="o", label="Start", zorder=5)
        ax1.scatter(xs[-1], ys[-1], c="red", s=80, marker="x", label="End", zorder=5)

        # 标记异常点
        if self.anomaly_records:
            anomaly_xs = [r["kf_position"][0] for r in self.anomaly_records]
            anomaly_ys = [r["kf_position"][1] for r in self.anomaly_records]
            ax1.scatter(anomaly_xs, anomaly_ys, c="orange", s=30, marker="^",
                        alpha=0.8, label=f"Anomalies ({len(self.anomaly_records)})")

        ax1.set_xlabel("X (m)")
        ax1.set_ylabel("Y (m)")
        ax1.set_title("XY Plane Trajectory")
        ax1.legend(fontsize=7)
        ax1.grid(True, alpha=0.3)
        ax1.axis("equal")

        # 子图2: 位置随时间变化
        ax2 = axes[0, 1]
        times_rel = [t - self.all_timestamps[0] for t in self.all_timestamps]
        ax2.plot(times_rel, xs, label="X", linewidth=0.8)
        ax2.plot(times_rel, ys, label="Y", linewidth=0.8)
        ax2.plot(times_rel, zs, label="Z", linewidth=0.8)
        ax2.set_xlabel("Time (s)")
        ax2.set_ylabel("Position (m)")
        ax2.set_title("Position vs Time")
        ax2.legend(fontsize=7)
        ax2.grid(True, alpha=0.3)

        # 子图3: Z 轴轨迹
        ax3 = axes[1, 0]
        ax3.plot(times_rel, zs, "g-", linewidth=0.8)
        ax3.set_xlabel("Time (s)")
        ax3.set_ylabel("Z (m)")
        ax3.set_title("Z Height vs Time")
        ax3.grid(True, alpha=0.3)

        # 子图4: 统计摘要
        ax4 = axes[1, 1]
        ax4.axis("off")
        stats = self.detector.get_window_stats()
        stats_text = (
            f"=== Odometry Monitor Summary ===\n\n"
            f"Total samples: {stats['count']}\n"
            f"Total distance: {stats['total_distance']:.3f} m\n"
            f"Mean speed: {stats['mean_speed']:.3f} m/s\n"
            f"Max speed: {stats['max_speed']:.3f} m/s\n"
            f"Anomalies detected: {len(self.anomaly_records)}\n"
            f"\nStart: ({xs[0]:.3f}, {ys[0]:.3f}, {zs[0]:.3f})\n"
            f"End:   ({xs[-1]:.3f}, {ys[-1]:.3f}, {zs[-1]:.3f})\n"
            f"\nDuration: {self.all_timestamps[-1] - self.all_timestamps[0]:.1f} s\n"
        )
        ax4.text(0.1, 0.5, stats_text, fontfamily="monospace", fontsize=10,
                 verticalalignment="center", transform=ax4.transAxes)

        plt.tight_layout()
        plot_path = os.path.join(self.output_dir, f"trajectory_{self.run_id}.png")
        fig.savefig(plot_path, dpi=150, bbox_inches="tight")
        plt.close(fig)
        self.get_logger().info(f"轨迹图已保存: {plot_path}")

    def destroy_node(self):
        """清理资源"""
        self.get_logger().info("正在保存最终结果...")
        self.save_trajectory_plot()
        self.csv_file.close()
        self.anomaly_csv_file.close()

        self.get_logger().info(f"CSV 数据已保存: {self.output_dir}/odom_log_{self.run_id}.csv")
        self.get_logger().info(f"异常日志已保存: {self.output_dir}/anomaly_log_{self.run_id}.csv")
        self.get_logger().info(f"共检测到 {len(self.anomaly_records)} 个异常事件")

        super().destroy_node()


# ============================================================
#  主函数
# ============================================================
def main():
    # 默认输出到脚本所在目录下的 path/
    script_dir = os.path.dirname(os.path.abspath(__file__))

    parser = argparse.ArgumentParser(description="GLIM 里程计监控程序")
    parser.add_argument("--output", "-o", default=os.path.join(script_dir, "path"),
                        help=f"输出目录 (默认: {os.path.join(script_dir, 'path')})")
    parser.add_argument("--pose-topic", default="/glim_ros/pose_corrected",
                        help="GLIM 位姿话题 (默认: /glim_ros/pose_corrected)")
    parser.add_argument("--window-size", type=int, default=50,
                        help="滑动窗口大小 (默认: 50)")
    parser.add_argument("--jump-threshold", type=float, default=0.5,
                        help="位置跳变阈值/米 (默认: 0.5)")
    parser.add_argument("--velocity-threshold", type=float, default=2.0,
                        help="速度异常阈值/m/s (默认: 2.0)")
    parser.add_argument("--kf-process-noise", type=float, default=0.01,
                        help="卡尔曼滤波过程噪声 (默认: 0.01)")
    parser.add_argument("--kf-measurement-noise", type=float, default=0.1,
                        help="卡尔曼滤波观测噪声 (默认: 0.1)")
    args = parser.parse_args()

    config = {
        "pose_topic": args.pose_topic,
        "window_size": args.window_size,
        "position_jump_threshold": args.jump_threshold,
        "velocity_outlier_threshold": args.velocity_threshold,
        "kf_process_noise": args.kf_process_noise,
        "kf_measurement_noise": args.kf_measurement_noise,
        "kf_dt": 0.1,
        "innovation_threshold": 1.0,
    }

    rclpy.init(args=sys.argv)
    node = GlimOdomMonitorNode(output_dir=args.output, config=config)

    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        print("\n[监控] 收到中断信号, 正在退出...")
    finally:
        node.destroy_node()
        try:
            rclpy.shutdown()
        except Exception:
            pass
        print("[监控] 已退出")


if __name__ == "__main__":
    main()
