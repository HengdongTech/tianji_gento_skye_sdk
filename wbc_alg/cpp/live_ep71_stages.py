"""WBC 单次回放两条 EP71 录制之一。默认仅预览参数，不连接 ROS。"""
import argparse
import hashlib
import io
import math
import os
from pathlib import Path
import re
import subprocess
import sys
import tempfile
import time

import h5py
import numpy as np


DURATION_NS = 11_754_780_725
DEFAULT_CLEARANCE = (20., 5.)
EP71 = "ec233d449f3d336eae284e0731871b08e89d20e35fa7b7b36fe6f936aaeae1cf"
FLIP71 = "d4d01e9a4e915726618f23b022457c6694ffebabefd9e2135d4cf2b1f9fd36fb"
FLIP_NS = 15_600_000_381
FLIP_FILE = "episode_MoveFlipOneNewHome_ep71_recorded.hdf5"
MODE3 = {"left_arm": 2, "right_arm": 2, "head": 1, "body": 1, "lift": 1}


def require(ok, message):
    if not ok:
        raise SystemExit("STOP · " + message)


def prepare(source, dest, trajectory="parcel"):
    require(trajectory in ("parcel", "flip"), "未知 EP71 轨迹")
    data = source.read_bytes()
    if trajectory == "flip":
        # Preserve the exact 30 Hz recording used as input to scheme 5. This
        # layout already starts at the first action and needs no state crop.
        require(hashlib.sha256(data).hexdigest() == FLIP71, "方案五原始录制校验失败")
        with h5py.File(io.BytesIO(data), "r") as f:
            x = f["action"][:]
            t = f["timestamps/action_ns"][:].astype(np.int64)
        require(x.shape == (469, 21) and np.isfinite(x).all()
                and t.shape == (469,) and t[0] == 0 and t[-1] == FLIP_NS
                and np.all(np.diff(t) > 0), "MoveFlipOneNewHome EP71 数据不完整")
        with dest.open("xb") as out:
            out.write(data)
        return
    require(hashlib.sha256(data).hexdigest() == EP71,
            "第 71 条原始数据校验失败")
    with h5py.File(io.BytesIO(data), "r") as f:
        t = f["states/timestamp_ns"][:].astype(np.int64)
        first = int(f["actions/timestamp_ns"][0])
        index = int(np.argmin(abs(t-first)))
        x = f["states/values"][index:]
    require(index == 497 and abs(int(t[index])-first) < 5_000_000
            and x.shape == (1167, 21) and np.isfinite(x).all()
            and np.all(np.diff(t) > 0) and t[-1]-t[index] == DURATION_NS,
            "未找到完整且连续的正式动作，取消启动")
    with h5py.File(dest, "x") as out:
        out["states/values"] = x
        out["states/timestamp_ns"] = t[index:]
        out.attrs["source_start_index"] = index
        out.attrs["source_sha256"] = EP71


def check_observation(text, clearance=DEFAULT_CLEARANCE):
    pattern = r"joints=([^\n]+?)\s+head=.*?TCP_offset_mm/deg=([\d.eE+-]+)/([\d.eE+-]+)"
    pose = re.search(pattern, text)
    gaps = re.search(r"capped at 300\)=([\d.eE+-]+)/([\d.eE+-]+)", text)
    require(pose and gaps, "未能读取真机姿态或模型间距")
    joints, mm, deg = pose.groups()
    q = np.array([float(n) for n in joints.split()])
    body, hand = map(float, gaps.groups())
    require(q.shape == (17,) and np.isfinite(q).all() and
            all(math.isfinite(x) for x in (float(mm), float(deg), body, hand)),
            "无效反馈")
    # Match upstream realtime.Controller.approach. The native controller
    # repeats this check on fresh feedback after operator confirmation.
    require(0 <= float(mm) <= 300 and 0 <= float(deg) <= 60,
            f"首帧 TCP 偏差 {mm} mm / {deg}° 超出接近范围 300 mm / 60°")
    require(body >= clearance[0] and hand >= clearance[1],
            f"起点模型间距不足，身体/手部实测 {body:g}/{hand:g} mm，要求 {clearance[0]:g}/{clearance[1]:g} mm")


def check_faults(reply):
    require(reply and reply.success, "无法确认故障状态")
    seen = {f.component: f for f in reply.faults}
    require(all(name in seen for name in MODE3), "部件反馈不完整")
    for name, expected in MODE3.items():
        f = seen[name]
        require(not f.has_fault and not f.state_error_code and not any(f.servo_error_codes),
                name + " 报故障，不自动清故障")
        require(f.current_state == f.commanded_state == expected,
                name + " 状态与本机模式 3 配置不符，请在现场控制台核对")


def check_ros():
    import rclpy
    from rclpy.qos import QoSProfile, DurabilityPolicy, ReliabilityPolicy
    from marvin_msgs.srv import GetRobotFaults
    from std_msgs.msg import Int32
    rclpy.init(args=[])
    node = rclpy.create_node("ep71_preflight_" + str(os.getpid()))
    try:
        modes = []
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE,
                         durability=DurabilityPolicy.TRANSIENT_LOCAL)
        node.create_subscription(Int32, "/tj/control/input_mode", lambda m: modes.append(m.data), qos)
        client = node.create_client(GetRobotFaults, "/tj/control/get_faults")
        require(client.wait_for_service(timeout_sec=3.), "故障查询服务不可用")
        future = client.call_async(GetRobotFaults.Request())
        deadline = time.monotonic() + 4.
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=.05)
            if future.done() and modes and deadline - time.monotonic() < 3.:
                break
        require(future.done(), "查询故障超时")
        check_faults(future.result())
        require(modes, "没有读到 /tj/control/input_mode，无法核实当前控制源")
        require(modes[-1] == 0, f"input_mode={modes[-1]}，请由现场人员先释放当前控制源至 idle")
        for side in ("A", "B", "body", "head"):
            topic = "/tj/control/user/joint_cmd_" + side
            require(not node.count_publishers(topic), topic + " 已有其他发布者")
            require(node.count_subscribers(topic) > 0, topic + " 无控制器订阅")
    finally:
        node.destroy_node()
        rclpy.shutdown()


def validate_request(speed, seconds, *, require_speed=True):
    if require_speed or speed is not None:
        require(speed is not None and 0 < speed <= 1, "请指定 --speed，范围为 0 < speed ≤ 1")
    require(seconds is None or (math.isfinite(seconds) and seconds > 0),
            "--seconds 必须是有限正数，整段回放请省略该参数")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--trajectory", choices=("parcel", "flip"), default="parcel",
                        help="parcel 为 MoveParcelNew（默认），flip 为方案五原录制 MoveFlipOneNewHome")
    action = parser.add_mutually_exclusive_group()
    action.add_argument("--status", action="store_true", help="预览本次参数并查看最近的本地结果（默认）")
    action.add_argument("--observe", action="store_true", help="只读一次关节反馈，检查起点与模型间距")
    action.add_argument("--execute", action="store_true", help="真机运行一次，须在现场终端确认 MOVE")
    parser.add_argument("--speed", type=float, metavar="S", help="播放倍率，0 < S ≤ 1，执行时必填")
    parser.add_argument("--seconds", type=float, metavar="T", help="正式播放阶段的时间上限，省略即全程")
    filtering = parser.add_mutually_exclusive_group()
    filtering.add_argument("--filter", type=float, nargs="?", const=10., dest="hz", metavar="HZ",
                           help="低通滤波截止频率，默认 10 Hz，0 < HZ ≤ 30")
    filtering.add_argument("--filter-hz", type=float, dest="hz", metavar="HZ", help="指定滤波频率")
    parser.set_defaults(hz=10.)
    clearance = parser.add_mutually_exclusive_group()
    clearance.add_argument("--collision", type=float, nargs="*", metavar="MM", dest="clearance",
                           help="保留主动自碰撞保护，可指定身体和手部间距，如 --collision 25 8，默认 20 5 mm")
    clearance.add_argument("--clearance-mm", type=float, nargs=2, dest="clearance",
                           metavar=("BODY", "HAND"), help="设置反馈模型自碰撞检查的身体、手部最小间距")
    args = parser.parse_args(argv)
    validate_request(args.speed, args.seconds, require_speed=args.execute)
    require(0 < args.hz <= 30, "滤波截止频率范围为 0 < Hz ≤ 30")
    args.clearance = tuple(args.clearance or DEFAULT_CLEARANCE)
    require(len(args.clearance) == 2, "--collision 可不带值或指定两个值，依次为身体、手部间距（mm）")
    body, hand = args.clearance
    require(20 <= body <= 300 and 5 <= hand <= 300,
            "模型检查范围为身体 20–300 mm、手部 5–300 mm")
    return args


def describe(args):
    flip = args.trajectory == "flip"
    label = "MoveFlipOneNewHome · 469 帧" if flip else "MoveParcelNew · 1167 帧"
    mode = "真机请求" if args.execute else "只读反馈" if args.observe else "参数预览"
    speed = f"{args.speed:g} 倍" if args.speed is not None else "未指定"
    limit = "全程" if args.seconds is None else f"上限 {args.seconds:g} 秒"
    print(f"{label} · EP71 · {mode} · 速度 {speed} · {limit}")
    if args.speed is not None:
        full = (FLIP_NS if flip else DURATION_NS) * 1e-9 / args.speed
        duration = min(full, args.seconds) if args.seconds is not None else full
        print(f"预计正式播放 {duration:.3f} 秒，未计入接近起点和收尾时间。")
    body, hand = args.clearance
    print(f"滤波 {args.hz:g} Hz · 自碰撞保护开启 · 反馈最小间距要求（身体/手部）{body:g}/{hand:g} mm · 夹爪无指令",
          flush=True)
    print("关节跟踪 22701ff · 保持期 10 mm / 5° · 运行期 20 mm / 10° · TCP 跟踪误差用于记录", flush=True)


def status(build, trajectory="parcel"):
    prefixes = ("flip71.",) if trajectory == "flip" else ("trial.", "live71_full.")
    summaries = [path for prefix in prefixes
                 for path in build.glob(prefix + "*/live.csv.result.txt")]
    if summaries:
        latest = max(summaries, key=lambda p: p.stat().st_mtime_ns)
        print("最近一次保存的运行结果（历史版本可能使用不同判据）", latest)
        print(latest.read_text().rstrip())
    else:
        logs = [path for prefix in prefixes for path in build.glob(prefix + "*/live.csv")]
        if logs:
            print("旧记录没有退出摘要，最近的 CSV", max(logs, key=lambda p: p.stat().st_mtime_ns))
        else:
            print("暂无已保存的运行摘要。")
    print("仅查询本地记录。未连接 ROS，未启动运动，参数不会保存。")


def native_command(args, exe, clip, models, log=None):
    cmd = [str(exe), str(clip), "--model", str(models), "--filter-hz", str(args.hz), "--collision"]
    if log is None:
        return cmd + ["--observe"]
    require(args.execute and args.speed is not None, "真机执行需要 --execute 和 --speed")
    cmd += ["--execute", "--full71", "--speed", str(args.speed), "--log", str(log),
            "--clearance-mm", *map(str, args.clearance)]
    if args.trajectory == "flip":
        cmd.append("--flip71")
    if args.seconds is not None:
        cmd += ["--seconds", str(args.seconds)]
    return cmd


def observe(args, exe, clip, models):
    result = subprocess.run(native_command(args, exe, clip, models), stdout=subprocess.PIPE,
                            text=True, check=True, timeout=12)
    print(result.stdout, end="", flush=True)
    check_observation(result.stdout, args.clearance)


def main(argv=None):
    args = parse_args(argv)
    root = Path(__file__).resolve().parents[2] / "wbc_22701ff"
    build = root / "native/build-staged71"
    exe = build / "wbc_ros"
    models = root / "native/build/models"
    flip = args.trajectory == "flip"
    episode = root.parent / FLIP_FILE if flip else root / "raw_episode_000071.hdf5"
    describe(args)
    if not args.execute and not args.observe:
        status(build, args.trajectory)
        return
    require(os.access(exe, os.X_OK), "找不到 EP71 的 wbc_ros")
    require(episode.is_file(), f"找不到录制文件 {episode}")
    if args.observe:
        with tempfile.TemporaryDirectory(prefix="ep71-observe.") as tmp:
            clip = Path(tmp) / "episode71_aligned.hdf5"
            prepare(episode, clip, args.trajectory)
            observe(args, exe, clip, models)
        print("只读检查结束。未切换控制源，未发送运动指令。")
        return
    require(sys.stdin.isatty(), "仅允许现场人员使用交互终端")
    travel = "48" if flip else "58"
    print(f"双臂和躯干可能运动，录制的手部最大位移约 {travel} cm。程序不检测外部障碍物、人员或负载。"
          "请核准速度、起点、全程净空及停止距离，空载，人员退出运动范围并手握急停。"
          "上次异常未解决或现场条件未确认时请取消。", flush=True)
    out = Path(tempfile.mkdtemp(dir=build, prefix="flip71." if flip else "trial."))
    print("本次目录", out, flush=True)
    clip = out / "episode71_aligned.hdf5"
    prepare(episode, clip, args.trajectory)
    check_ros()
    observe(args, exe, clip, models)
    cmd = native_command(args, exe, clip, models, out / "live.csv")
    os.execv(str(exe), cmd)


if __name__ == "__main__":
    main()
