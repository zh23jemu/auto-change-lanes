import argparse
from contextlib import redirect_stderr, redirect_stdout
from datetime import datetime
import os
from pathlib import Path
import sys

import zidonghuandao as z


def parse_int_list(value):
    """把逗号分隔的整数列表解析成 Python 列表。"""
    if value is None or value.strip() == "":
        return []
    return [int(item.strip()) for item in value.split(",") if item.strip()]


def parse_float_list(value):
    """把逗号分隔的浮点数列表解析成 Python 列表。"""
    if value is None or value.strip() == "":
        return []
    return [float(item.strip()) for item in value.split(",") if item.strip()]


def reset_simulation_state():
    """清空全局状态，避免多次运行相互污染。"""
    z.vehicle_positions.clear()
    z.vehicle_speeds.clear()
    z.vehicle_accelerations.clear()
    z.vehicle_lanes.clear()
    z.communication_states.clear()
    z.mixed_lane_groups.clear()
    z.removed_vehicles.clear()


class TeeStream:
    """把输出同时写到控制台和日志文件。"""

    def __init__(self, *streams):
        self.streams = streams

    def write(self, data):
        for stream in self.streams:
            stream.write(data)
            stream.flush()
        return len(data)

    def flush(self):
        for stream in self.streams:
            stream.flush()


def with_timestamp_suffix(path_str):
    """给日志或图片文件名加上日期时间后缀，避免覆盖旧结果。"""
    path = Path(path_str)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    return path.with_name(f"{path.stem}_{timestamp}{path.suffix}")


def save_curves_plot(history, output_path):
    """把控制历史画成速度/加速度/位置曲线图。"""
    import matplotlib.pyplot as plt

    if not history:
        raise ValueError("没有可绘制的历史数据")

    times = [item["time"] for item in history]
    front_vehicle_id = history[0]["front_vehicle_id"]
    core_vehicle_id = history[0]["core_vehicle_id"]
    rear_vehicle_id = history[0]["rear_vehicle_id"]
    follower_group = history[0]["follower_group"]

    fig, axes = plt.subplots(3, 1, figsize=(12, 10), sharex=True)

    speed_ax, accel_ax, pos_ax = axes
    speed_ax.plot(times, [item["front_speed"] for item in history], label=f"front {front_vehicle_id}")
    speed_ax.plot(times, [item["core_speed"] for item in history], label=f"core {core_vehicle_id}")
    speed_ax.plot(times, [item["rear_speed"] for item in history], label=f"rear {rear_vehicle_id}")

    accel_ax.plot(times, [item["front_acceleration"] for item in history], label=f"front {front_vehicle_id}")
    accel_ax.plot(times, [item["core_acceleration"] for item in history], label=f"core {core_vehicle_id}")
    accel_ax.plot(times, [item["rear_acceleration"] for item in history], label=f"rear {rear_vehicle_id}")

    pos_ax.plot(times, [item["front_position"] for item in history], label=f"front {front_vehicle_id}")
    pos_ax.plot(times, [item["core_position"] for item in history], label=f"core {core_vehicle_id}")
    pos_ax.plot(times, [item["rear_position"] for item in history], label=f"rear {rear_vehicle_id}")

    for vehicle_id in follower_group:
        speed_ax.plot(times, [item["followers"][vehicle_id]["speed"] for item in history], "--", label=f"group {vehicle_id}")
        accel_ax.plot(times, [item["followers"][vehicle_id]["acceleration"] for item in history], "--", label=f"group {vehicle_id}")
        pos_ax.plot(times, [item["followers"][vehicle_id]["position"] for item in history], "--", label=f"group {vehicle_id}")

    speed_ax.set_ylabel("Speed (m/s)")
    speed_ax.set_title("Speed Curves")
    speed_ax.grid(True, alpha=0.3)
    speed_ax.legend(loc="best", ncol=2)

    accel_ax.set_ylabel("Acceleration (m/s^2)")
    accel_ax.set_title("Acceleration Curves")
    accel_ax.grid(True, alpha=0.3)
    accel_ax.legend(loc="best", ncol=2)

    pos_ax.set_ylabel("Position (m)")
    pos_ax.set_xlabel("Time (s)")
    pos_ax.set_title("Position Curves")
    pos_ax.grid(True, alpha=0.3)
    pos_ax.legend(loc="best", ncol=2)

    fig.tight_layout()
    output = Path(output_path)
    fig.savefig(output, dpi=160, bbox_inches="tight")
    plt.close(fig)
    return output


def run_demo(
    front_vehicle_id,
    core_vehicle_id,
    rear_vehicle_id,
    front_position,
    core_position,
    rear_position,
    front_speed,
    core_speed,
    rear_speed,
    follower_vehicle_ids,
    follower_position_offsets,
    control_duration,
    update_interval,
    print_interval,
    target_front_gap,
    target_rear_gap,
    min_safe_gap,
    convergence_tolerance,
    stable_steps_required,
    enable_plot,
    plot_output,
):
    """运行一个最小三车换道控制演示。"""
    reset_simulation_state()

    z.vehicle_positions[front_vehicle_id] = front_position
    z.vehicle_positions[core_vehicle_id] = core_position
    z.vehicle_positions[rear_vehicle_id] = rear_position

    z.vehicle_speeds[front_vehicle_id] = front_speed
    z.vehicle_speeds[core_vehicle_id] = core_speed
    z.vehicle_speeds[rear_vehicle_id] = rear_speed

    z.vehicle_lanes[front_vehicle_id] = "dedicated"
    z.vehicle_lanes[core_vehicle_id] = "mixed"
    z.vehicle_lanes[rear_vehicle_id] = "dedicated"

    group_vehicles = [core_vehicle_id]
    if follower_vehicle_ids:
        if follower_position_offsets and len(follower_position_offsets) != len(follower_vehicle_ids):
            raise ValueError("跟随车辆ID数量与位置偏移数量不一致")

        if not follower_position_offsets:
            follower_position_offsets = [
                (index + 1) * -10.0 for index in range(len(follower_vehicle_ids))
            ]

        for vehicle_id, offset in zip(follower_vehicle_ids, follower_position_offsets):
            z.vehicle_positions[vehicle_id] = core_position + offset
            z.vehicle_speeds[vehicle_id] = core_speed
            z.vehicle_lanes[vehicle_id] = "mixed"
            group_vehicles.append(vehicle_id)

    print("===== Demo 参数 =====")
    print(
        f"车辆ID: front={front_vehicle_id}, core={core_vehicle_id}, rear={rear_vehicle_id}"
    )
    print(
        f"初始位置: front={front_position:.2f} m, core={core_position:.2f} m, rear={rear_position:.2f} m"
    )
    print(
        f"初始速度: front={front_speed:.2f} m/s, core={core_speed:.2f} m/s, rear={rear_speed:.2f} m/s"
    )
    print(
        f"控制参数: duration={control_duration:.2f}s, dt={update_interval:.2f}s, "
        f"print_interval={print_interval:.2f}s"
    )
    print(
        f"目标间距: front_gap={target_front_gap:.2f} m, rear_gap={target_rear_gap:.2f} m, "
        f"min_safe_gap={min_safe_gap:.2f} m"
    )
    if follower_vehicle_ids:
        follower_desc = ", ".join(
            f"{vehicle_id}(offset={offset:+.2f}m)"
            for vehicle_id, offset in zip(follower_vehicle_ids, follower_position_offsets)
        )
        print(f"群组跟随车辆: {follower_desc}")

    history = []

    result = z.lane_change_control(
        front_vehicle_id,
        core_vehicle_id,
        rear_vehicle_id,
        group_vehicles=group_vehicles,
        control_duration=control_duration,
        update_interval=update_interval,
        print_interval=print_interval,
        target_front_gap=target_front_gap,
        target_rear_gap=target_rear_gap,
        min_safe_gap=min_safe_gap,
        convergence_tolerance=convergence_tolerance,
        stable_steps_required=stable_steps_required,
        history_collector=history,
    )

    final_front_gap = z.vehicle_positions[front_vehicle_id] - z.vehicle_positions[core_vehicle_id]
    final_rear_gap = z.vehicle_positions[core_vehicle_id] - z.vehicle_positions[rear_vehicle_id]

    print("\n===== Demo 结果 =====")
    print(f"控制结果: {result}")
    print(
        f"最终位置: front={z.vehicle_positions[front_vehicle_id]:.2f} m, "
        f"core={z.vehicle_positions[core_vehicle_id]:.2f} m, "
        f"rear={z.vehicle_positions[rear_vehicle_id]:.2f} m"
    )
    print(
        f"最终速度: front={z.vehicle_speeds[front_vehicle_id]:.2f} m/s, "
        f"core={z.vehicle_speeds[core_vehicle_id]:.2f} m/s, "
        f"rear={z.vehicle_speeds[rear_vehicle_id]:.2f} m/s"
    )
    print(
        f"最终加速度: front={z.vehicle_accelerations.get(front_vehicle_id, 0.0):.2f} m/s^2, "
        f"core={z.vehicle_accelerations.get(core_vehicle_id, 0.0):.2f} m/s^2, "
        f"rear={z.vehicle_accelerations.get(rear_vehicle_id, 0.0):.2f} m/s^2"
    )
    print(
        f"最终间距: 前车-核心={final_front_gap:.2f} m, 核心-后车={final_rear_gap:.2f} m"
    )
    print(
        f"核心车控制结果: 车辆 {core_vehicle_id}, 位置={z.vehicle_positions[core_vehicle_id]:.2f} m, "
        f"速度={z.vehicle_speeds[core_vehicle_id]:.2f} m/s, "
        f"加速度={z.vehicle_accelerations.get(core_vehicle_id, 0.0):.2f} m/s^2"
    )
    if follower_vehicle_ids:
        print("群组同步结果:")
        for vehicle_id in follower_vehicle_ids:
            print(
                f"  跟随车辆 {vehicle_id}: 位置={z.vehicle_positions[vehicle_id]:.2f} m, "
                f"速度={z.vehicle_speeds[vehicle_id]:.2f} m/s, "
                f"加速度={z.vehicle_accelerations.get(vehicle_id, 0.0):.2f} m/s^2"
            )

    if enable_plot:
        plot_path = save_curves_plot(history, plot_output)
        print(f"曲线图已保存到: {plot_path}")
        try:
            os.startfile(str(plot_path))
            print(f"已自动打开曲线图: {plot_path}")
        except Exception as exc:
            print(f"自动打开曲线图失败: {exc}")


def build_parser():
    parser = argparse.ArgumentParser(
        description="运行自动换道控制演示。前车速度保持不变，只控制核心换道车和后车的加速度。",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )

    vehicle_group = parser.add_argument_group("车辆参数")
    vehicle_group.add_argument("--front-id", type=int, default=1, help="前车ID。控制阶段把这辆车作为恒速参考车。")
    vehicle_group.add_argument("-c", "--core-id", type=int, default=101, help="核心换道车ID。控制器会调整这辆车的加速度和速度。")
    vehicle_group.add_argument("--rear-id", type=int, default=2, help="后车ID。控制器会协调这辆车与核心换道车形成目标间距。")
    vehicle_group.add_argument("--front-position", type=float, default=230.0, help="前车初始位置，单位米。数值越大表示越靠上游。")
    vehicle_group.add_argument("-x", "--core-position", type=float, default=150.0, help="核心车辆初始位置，单位米。应位于前车和后车之间。")
    vehicle_group.add_argument("--rear-position", type=float, default=130.0, help="后车初始位置，单位米。应小于核心车辆位置。")
    vehicle_group.add_argument("--front-speed", type=float, default=30.0, help="前车初始速度，单位 m/s。控制过程中保持恒定。")
    vehicle_group.add_argument("-v", "--core-speed", type=float, default=27.0, help="核心车辆初始速度，单位 m/s。")
    vehicle_group.add_argument("--rear-speed", type=float, default=28.0, help="后车初始速度，单位 m/s。")
    vehicle_group.add_argument(
        "-g",
        "--group-ids",
        type=parse_int_list,
        default=[],
        help="跟随核心车辆同步运动的群组车辆ID列表，使用逗号分隔，例如 101,103。",
    )
    vehicle_group.add_argument(
        "--group-offsets",
        type=parse_float_list,
        default=[],
        help="群组车辆相对核心车辆的位置偏移列表，单位米，使用逗号分隔，例如 10,-10。正值表示在核心车前方。",
    )

    control_group = parser.add_argument_group("控制参数")
    control_group.add_argument("-t", "--duration", type=float, default=10.0, help="控制总时长，单位秒。达到收敛条件时可能提前结束。")
    control_group.add_argument("-d", "--dt", type=float, default=0.1, help="控制器更新步长，单位秒。越小更新越频繁。")
    control_group.add_argument("-p", "--print-interval", type=float, default=1.0, help="状态日志打印间隔，单位秒。")
    control_group.add_argument("-f", "--target-front-gap", type=float, default=z.TARGET_LANE_CHANGE_GAP, help="目标前向间距，单位米，即前车到核心车辆的期望距离。")
    control_group.add_argument("-r", "--target-rear-gap", type=float, default=z.TARGET_LANE_CHANGE_GAP, help="目标后向间距，单位米，即核心车辆到后车的期望距离。")
    control_group.add_argument("-m", "--min-safe-gap", type=float, default=z.MIN_CONTROL_SAFE_GAP, help="控制阶段允许的最小安全间距，单位米。")
    control_group.add_argument("--plot", action="store_true", help="控制结束后生成速度/加速度/位置曲线图。")
    control_group.add_argument("--plot-output", type=str, default="demo_curves.png", help="曲线图输出路径。实际保存时会自动追加日期时间后缀。")
    control_group.add_argument("--log-file", type=str, default="run_demo.log", help="把控制台输出同步保存到日志文件。实际保存时会自动追加日期时间后缀。")

    convergence_group = parser.add_argument_group("收敛参数")
    convergence_group.add_argument("-e", "--convergence-tolerance", type=float, default=2.0, help="判定收敛时允许的目标间距误差，单位米。")
    convergence_group.add_argument("-s", "--stable-steps", type=int, default=5, help="连续多少个控制步都满足收敛条件后，提前结束控制。")

    return parser


if __name__ == "__main__":
    args = build_parser().parse_args()
    log_path = with_timestamp_suffix(args.log_file)
    with log_path.open("w", encoding="utf-8") as log_fp:
        tee_stdout = TeeStream(sys.__stdout__, log_fp)
        tee_stderr = TeeStream(sys.__stderr__, log_fp)
        with redirect_stdout(tee_stdout), redirect_stderr(tee_stderr):
            print(f"日志文件: {log_path.resolve()}")
            plot_output = with_timestamp_suffix(args.plot_output) if args.plot else args.plot_output
            run_demo(
                front_vehicle_id=args.front_id,
                core_vehicle_id=args.core_id,
                rear_vehicle_id=args.rear_id,
                front_position=args.front_position,
                core_position=args.core_position,
                rear_position=args.rear_position,
                front_speed=args.front_speed,
                core_speed=args.core_speed,
                rear_speed=args.rear_speed,
                follower_vehicle_ids=args.group_ids,
                follower_position_offsets=args.group_offsets,
                control_duration=args.duration,
                update_interval=args.dt,
                print_interval=args.print_interval,
                target_front_gap=args.target_front_gap,
                target_rear_gap=args.target_rear_gap,
                min_safe_gap=args.min_safe_gap,
                convergence_tolerance=args.convergence_tolerance,
                stable_steps_required=args.stable_steps,
                enable_plot=args.plot,
                plot_output=plot_output,
            )
