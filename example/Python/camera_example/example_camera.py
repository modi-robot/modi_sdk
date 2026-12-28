"""直接调用 MODI Python SDK，统计一台相机的彩色和深度获取频率。

运行：python3 example_camera.py <chassis_id> <camera_name> --domain-id 0
读取 RGB8、Z16，同机优先共享内存、跨机 UDP；示例通过 SDK 设置 1280×720、30 FPS。
两路独立读取，按 SDK 成功获取的新样本计数，终端每秒刷新一次。
Ctrl+C 退出；程序不保存采集数据。
SDK 诊断日志使用运行工作区 log/camera/modi_camera_client_<uid>_<pid>.log。
"""

import argparse
import os
from pathlib import Path
import pwd
import sys
from threading import Event, Lock, Thread
import time


def main():
    # 1. 从命令行读取底盘 ID、相机名称和 DDS 域。
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("chassis_id", help="公共配置中的 system.chassis_id")
    parser.add_argument("camera_name", help="相机配置中的逻辑名称")
    parser.add_argument("--domain-id", type=int, default=0, help="DDS 域编号")
    args = parser.parse_args()
    if not 0 <= args.domain_id <= 232:
        parser.error("--domain-id 必须在 0～232")
    name = args.camera_name

    client = None
    camera = None
    started_here = False
    reader_threads = []
    stop_reading = Event()
    sample_lock = Lock()
    try:
        from py_modi_sdk import RobotClient

        # 2. SDK 诊断日志交给 modi_logger，使用服务端的运行工作区。
        workspace_root = os.environ.get("MODI_WS_ROOT")
        if workspace_root:
            workspace_root = Path(workspace_root).absolute()
        else:
            user_home = Path.home()
            if os.environ.get("SUDO_USER") not in (None, "", "root"):
                try:
                    user_home = Path(pwd.getpwnam(os.environ["SUDO_USER"]).pw_dir)
                except KeyError:
                    pass
            workspace_root = user_home / "modi_ws"
        log_file = str(
            workspace_root / "log" / "camera"
            / f"modi_camera_client_{os.getuid()}_{os.getpid()}.log"
        )

        # 3. 创建并启动 SDK 客户端；100 Hz 是客户端通信轮询频率。
        config = RobotClient.Config()
        config.target_robot_id = args.chassis_id
        config.domain_id = args.domain_id
        config.spin_frequency_hz = 100.0
        config.log_file_path = log_file
        client = RobotClient(config)
        if not client.start():
            raise SystemExit("SDK 客户端启动失败")
        camera = client.camera()

        # 4. 查询相机名称和硬件能力；错误码 0 表示成功。
        result, names = camera.get_camera_names()
        if result != 0:
            raise SystemExit(f"get_camera_names() 失败：{result}")
        if name not in names:
            raise SystemExit(f"服务端未配置相机 {name}，现有相机：{names}")
        result, info = camera.get_camera_info(name)
        if result != 0:
            raise SystemExit(f"get_camera_info() 失败：{result}")
        model = info.model or "未知型号"

        # 5. 停止状态下通过 SDK 设置 RGB-D 档位并启动。
        result, state = camera.get_camera_state(name)
        if result != 0:
            raise SystemExit(f"get_camera_state() 失败：{result}")
        if state.running:
            startup_status = "相机已在采集，沿用现有参数。"
        else:
            result = camera.set_camera_resolution(name, 1280, 720)
            if result != 0:
                raise SystemExit(f"set_camera_resolution() 失败：{result}")
            result = camera.set_camera_frame_rate(name, 30)
            if result != 0:
                raise SystemExit(f"set_camera_frame_rate(30) 失败：{result}")
            result = camera.start_camera(name)
            if result != 0:
                raise SystemExit(f"start_camera() 失败：{result}")
            started_here = True
            startup_status = "相机由本进程按 RGB、Depth 1280×720、30 FPS 启动。"

        samples = {
            stream: {
                "count": 0, "time": 0.0,
                "width": 0, "height": 0, "format": "--",
                "group_id": 0,
                "frame_number": 0, "timestamp_ms": 0.0, "time_domain": "",
                "status": "等待首次读取",
            }
            for stream in ("Color", "Depth")
        }
        previous_counts = dict.fromkeys(samples, 0)
        last_report = time.monotonic()

        # 6. 两个线程分别直接读取彩色和深度图像。
        for stream in samples:
            reader = Thread(
                target=read_camera,
                args=(camera, name, stream, samples, sample_lock, stop_reading),
                name=f"camera-{stream}",
            )
            reader_threads.append(reader)
            reader.start()

        # 7. 每秒打印实际收到的图像档位及新样本获取频率。
        while not stop_reading.wait(1.0):
            with sample_lock:
                latest = {stream: dict(sample) for stream, sample in samples.items()}
                now = time.monotonic()
            elapsed = now - last_report
            last_report = now
            lines = [
                f"{name} | {model} | domain={args.domain_id} chassis={args.chassis_id}",
                startup_status,
                "SDK 新样本获取频率（成功读取新帧） | 每秒刷新 | Ctrl+C 退出",
            ]
            for stream, sample in latest.items():
                hz = (sample["count"] - previous_counts[stream]) / elapsed
                previous_counts[stream] = sample["count"]
                age = f"{now - sample['time']:.2f}s" if sample["count"] else "--"
                lines.append(
                    f"{stream:<5} {hz:7.2f} Hz  "
                    f"{sample['width']}x{sample['height']} {sample['format']}  "
                    f"group={sample['group_id']}  "
                    f"frame={sample['frame_number']}  "
                    f"time={sample['timestamp_ms']:.3f} ms ({sample['time_domain']})  "
                    f"age={age}  {sample['status']}"
                )
            print(("\033[2J\033[H" if sys.stdout.isatty() else "")
                  + "\n".join(lines), flush=True)

    except KeyboardInterrupt:
        print("\n结束读取。", flush=True)
    finally:
        # 8. 在途读取结束后，停止本进程启动的采集并释放客户端。
        stop_reading.set()
        for reader in reader_threads:
            if reader.ident is not None:
                reader.join()
        if started_here and camera is not None:
            try:
                result = camera.stop_camera(name)
                print(f"{name}：stop_camera() 返回 {result}", flush=True)
            except Exception as error:
                print(f"{name}：stop_camera() 异常：{error}", flush=True)
        try:
            if client is not None:
                client.stop()
        except Exception as error:
            print(f"SDK 客户端停止异常：{error}", flush=True)


def read_camera(camera, name, stream, samples, sample_lock, stop_reading):
    """读取线程直接调用 SDK，仅保留计数和图像元数据。"""
    while not stop_reading.is_set():
        try:
            if stream == "Color":
                result, image = camera.get_color_image(name)
            else:
                result, image = camera.get_depth_image(name)
            now = time.monotonic()
            with sample_lock:
                sample = samples[stream]
                if result == 0:
                    stamp = image.stamp
                    sample["count"] += 1
                    sample["time"] = now
                    sample["width"] = image.width
                    sample["height"] = image.height
                    sample["format"] = image.format
                    sample["group_id"] = stamp.group_id
                    sample["frame_number"] = stamp.frame_number
                    sample["timestamp_ms"] = stamp.timestamp_ms
                    sample["time_domain"] = stamp.time_domain
                    sample["status"] = "读取成功"
                else:
                    sample["status"] = f"SDK 返回错误 {result}"
            stop_reading.wait(0.001 if result == 0 else 0.1)
        except Exception as error:
            with sample_lock:
                samples[stream]["status"] = f"读取异常：{error}"
            stop_reading.wait(0.5)


if __name__ == "__main__":
    main()
