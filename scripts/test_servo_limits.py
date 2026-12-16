#!/usr/bin/env python3
"""Interactive C63A Servo Zero-Point & Left/Right Limit Hardware Inspector (20 Hz).

Safety guarantees:
1. Requires explicit interactive confirmation that all 4 wheels are lifted off the ground
   before sending ANY control frames.
2. Checks :8080 Web Console E-STOP latch first (never bypasses latched E-STOP).
3. Enforces staged stepping interlock ([w] 0.0 -> [1]/[4] 0.6 -> [2]/[5] 1.2 -> [3]/[6] 1.8)
   plus a 20 Hz slew-rate ramp so the servo never slams into mechanical end-stops.
4. Auto-returns to neutral (0.0, 0.0) on idle timeout (default 15s) to prevent stall overheating.
5. Sends 5 all-zero Twist frames on /cmd_vel (and 5 neutral + 2 safe-release frames on C63A UART)
   on [q], Ctrl+C, or SIGTERM.
6. Dual-path auto-adaptation:
   - If an external ROS 2 chassis driver is already subscribed to /cmd_vel, publishes /cmd_vel only.
   - If no node is subscribed to /cmd_vel (default bare base), publishes /cmd_vel AND directly
     drives /dev/ttyACM0 using C63A 11B protocol (7B..7D) while displaying live 20 Hz MCU feedback
     (Mode, D12 Servo PWM us, D13 ESC PWM us, Battery Voltage & min voltage sag, BattLatch).
"""
import argparse
import binascii
import json
import os
import select
import signal
import struct
import sys
import termios
import time
import tty
import urllib.request

import rclpy
from geometry_msgs.msg import Twist
from rclpy.node import Node

MODE_NAMES = {0: "MANUAL", 1: "AUTO", 2: "ESTOP", 3: "POWER", 4: "RC_LOST"}

# Mapping scale: angular.z = +1.80 rad/s (Left) <-> C63A steer_cmd = -1500
#                angular.z = -1.80 rad/s (Right) <-> C63A steer_cmd = +1500
MAX_ANG_RAD_S = 1.80
MAX_STEER_CMD = 1500
MICRO_VX_M_S = 0.05
MICRO_VX_C63A = 150  # C63A open-loop motor deadband threshold (~150 out of 300)


def build_c63a_frame(ctrl_mode: int, safety_flag: int, vx_cmd: int, steer_cmd: int) -> bytes:
    """Build 11-byte Orin -> C63A command frame:
    7B | ctrl_mode(0=AUTO,1=MON) | safety_flag(0=OK,1=STOP) | vx(i16 BE) | vy=0(i16 BE) | steer(i16 BE) | BCC | 7D
    """
    vx_c = max(-300, min(300, int(vx_cmd)))
    st_c = max(-1500, min(1500, int(steer_cmd)))
    body = struct.pack(">BBBhhh", 0x7B, ctrl_mode & 0xFF, safety_flag & 0xFF, vx_c, 0, st_c)
    bcc = 0
    for b in body:
        bcc ^= b
    return body + bytes([bcc, 0x7D])


def parse_c63a_rx(buf: bytearray) -> list[dict]:
    """Extract 40B v1 Status frames (A5 5A 01 28) and '#' debug lines from C63A stream."""
    events = []
    while buf:
        if buf[0] == 0x23:  # '#' debug ASCII line
            nl = buf.find(b"\n")
            if nl < 0:
                if len(buf) > 256:
                    del buf[:1]
                    continue
                break
            events.append({"kind": "debug", "text": bytes(buf[:nl]).decode("ascii", "replace").strip()})
            del buf[: nl + 1]
            continue

        if buf[0] == 0x7B:  # 24B legacy frame
            if len(buf) < 24:
                break
            f = bytes(buf[:24])
            bcc = 0
            for b in f[:22]:
                bcc ^= b
            if f[23] == 0x7D and bcc == f[22]:
                mv = struct.unpack_from(">H", f, 20)[0]
                events.append({"kind": "legacy", "mv": mv})
                del buf[:24]
            else:
                del buf[:1]
            continue

        if len(buf) >= 2 and buf[0] == 0xA5 and buf[1] == 0x5A:
            if len(buf) < 4:
                break
            ver, ln = buf[2], buf[3]
            if (ver, ln) not in ((1, 40), (2, 36)):
                del buf[:1]
                continue
            if len(buf) < ln:
                break
            f = bytes(buf[:ln])
            if ver == 2 and ln == 36:
                if binascii.crc_hqx(f[:32], 0xFFFF) == struct.unpack_from(">H", f, 32)[0]:
                    del buf[:36]
                else:
                    del buf[:1]
                continue
            if ver == 1 and ln == 40:
                if binascii.crc_hqx(f[:38], 0xFFFF) != struct.unpack_from(">H", f, 38)[0]:
                    del buf[:1]
                    continue
                mode, flags = f[4], f[5]
                d12, d13 = struct.unpack_from(">HH", f, 20)
                mv = struct.unpack_from(">H", f, 24)[0]
                events.append({
                    "kind": "status",
                    "mode": MODE_NAMES.get(mode, f"0x{mode:02X}"),
                    "flags": flags,
                    "d12_us": d12,
                    "d13_us": d13,
                    "volt_v": mv / 1000.0,
                    "estop_latch": bool(flags & 0x40),
                    "batt_latch": bool(flags & 0x80),
                })
                del buf[:40]
                continue

        del buf[:1]
    return events


def open_serial_raw(port: str, baud: int = 115200) -> int:
    bmap = {115200: termios.B115200, 230400: termios.B230400, 57600: termios.B57600}
    bconst = bmap.get(baud, termios.B115200)
    fd = os.open(port, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    attrs = termios.tcgetattr(fd)
    attrs[0] = 0
    attrs[1] = 0
    attrs[2] = termios.CS8 | termios.CREAD | termios.CLOCAL
    attrs[3] = 0
    attrs[4] = bconst
    attrs[5] = bconst
    attrs[6][termios.VMIN] = 0
    attrs[6][termios.VTIME] = 0
    termios.tcsetattr(fd, termios.TCSANOW, attrs)
    termios.tcflush(fd, termios.TCIOFLUSH)
    return fd


def check_web_console_state() -> dict:
    try:
        with urllib.request.urlopen("http://127.0.0.1:8080/api/status", timeout=1.2) as r:
            d = json.loads(r.read().decode("utf-8"))
            return {
                "online": True,
                "estop": bool(d.get("autonomy", {}).get("estop") or d.get("voxguard", {}).get("estop_latched")),
                "uart_port": d.get("uart_mon", {}).get("port"),
                "uart_open": bool(d.get("uart_mon", {}).get("open")),
            }
    except Exception:
        return {"online": False, "estop": False, "uart_port": None, "uart_open": False}


def set_web_console_uart_port(port: str, baud: int = 115200) -> bool:
    try:
        body = json.dumps({"port": port, "baud": baud}).encode("utf-8")
        req = urllib.request.Request(
            "http://127.0.0.1:8080/api/uart/port",
            data=body,
            headers={"Content-Type": "application/json"},
            method="POST",
        )
        with urllib.request.urlopen(req, timeout=1.8) as r:
            return r.status == 200
    except Exception:
        return False


def ang_to_c63a_steer(ang_rad_s: float) -> int:
    """Convert ROS +Z (left) / -Z (right) angular command to C63A steer_cmd (-1500=left, +1500=right)."""
    ratio = max(-1.0, min(1.0, float(ang_rad_s) / MAX_ANG_RAD_S))
    return int(round(-ratio * MAX_STEER_CMD))


def main():
    parser = argparse.ArgumentParser(
        description="C63A Servo Zero-Point & Left/Right Limit Interactive Hardware Tester (20 Hz)"
    )
    parser.add_argument("--port", default="/dev/ttyACM0", help="C63A USB-CDC serial port (default: /dev/ttyACM0)")
    parser.add_argument("--baud", type=int, default=115200, help="Serial baudrate (default: 115200)")
    parser.add_argument(
        "--uart",
        choices=["auto", "on", "off"],
        default="auto",
        help="Direct C63A UART bridge mode: 'auto' (enable if /cmd_vel has 0 subscribers), 'on', or 'off'",
    )
    parser.add_argument(
        "--idle-timeout",
        type=float,
        default=15.0,
        help="Auto-center servo & zero speed after N seconds without keypress (default: 15.0s)",
    )
    args = parser.parse_args()

    if not sys.stdin.isatty():
        print("[ERROR] 本脚本需要交互式终端运行（SSH 请务必加上 -t 参数，例如 ssh -t nvidia@...）", file=sys.stderr)
        sys.exit(1)

    web_st = check_web_console_state()
    if web_st["online"] and web_st["estop"]:
        print("[ABORT] 检测到 :8080 Web 控制台处于【急停锁存 (E-STOP)】状态！请先在网页解除急停后再运行。", file=sys.stderr)
        sys.exit(2)

    rclpy.init()
    node = Node("c63a_servo_limits_tester")
    pub_cmd = node.create_publisher(Twist, "/cmd_vel", 10)

    # Allow DDS discovery (0.45s) to detect any existing /cmd_vel subscriber
    t_disc = time.monotonic()
    while time.monotonic() - t_disc < 0.45:
        rclpy.spin_once(node, timeout_sec=0.05)
    cmd_vel_subs = node.count_subscribers("/cmd_vel")

    use_direct_uart = (args.uart == "on") or (args.uart == "auto" and cmd_vel_subs == 0)

    print("=" * 78)
    print("  C63A 舵机零点 (回中) 与左右极限打角交互式排查工具 (20 Hz)")
    print("=" * 78)
    print(f"  • ROS 2 话题   : /cmd_vel (当前外部订阅节点数: {cmd_vel_subs})")
    if use_direct_uart:
        print(f"  • 底层驱动通道 : 直连 C63A 串口 {args.port} @ {args.baud} (11B 7B..7D 协议 + 20Hz 状态回读)")
    else:
        print("  • 底层驱动通道 : 纯 ROS 2 /cmd_vel 发布模式 (由外部已运行的底盘节点负责串口收发)")
    print("  • 安全保护机制 : 分级互锁防跳变 + 20Hz 斜坡缓动 + 空闲超时自动回中 + 退出 5 帧归零")
    print("-" * 78)
    print("  【最高安全确认】开始发送控制帧前，请逐项核实：")
    print("    1. 小车四个轮子是否已【完全架空离地】（防止悬空微速测试时冲出）？")
    print("    2. 航模遥控器是否已开机、摇杆处于【回中位置】且未拨下急停开关？")
    print("    3. 车轮转向连杆周围是否无手指或异物遮挡？")
    print("-" * 78)

    try:
        ans = input("  请输入 YES (y/yes) 并回车确认已架空离地，其他任意键取消退出: ").strip().lower()
    except (EOFError, KeyboardInterrupt):
        ans = ""
    if ans not in ("y", "yes"):
        print("\n[SAFE EXIT] 未确认架空，未发送任何控制指令，安全退出。")
        node.destroy_node()
        rclpy.shutdown()
        return

    fd = None
    borrowed_web_port = False
    if use_direct_uart:
        if web_st["online"] and web_st["uart_open"] and web_st["uart_port"] == args.port:
            print(f"[INFO] 正在临时向 :8080 借用串口 {args.port} (切至 /dev/ttyGS0，退出时自动归还)...")
            if set_web_console_uart_port("/dev/ttyGS0", args.baud):
                borrowed_web_port = True
                time.sleep(0.35)
        try:
            fd = open_serial_raw(args.port, args.baud)
        except Exception as e:
            print(f"[ERROR] 无法打开串口 {args.port}: {e}", file=sys.stderr)
            if borrowed_web_port:
                set_web_console_uart_port(args.port, args.baud)
            node.destroy_node()
            rclpy.shutdown()
            sys.exit(3)

    stop_requested = False

    def _on_sig(signum, frame):
        nonlocal stop_requested
        stop_requested = True

    signal.signal(signal.SIGINT, _on_sig)
    signal.signal(signal.SIGTERM, _on_sig)

    target_ang = 0.0
    actual_ang = 0.0
    target_lin = 0.0
    last_key_ts = time.monotonic()
    notice = "已进入 20Hz 回中待命 (0.0)，请先观察前轮回中零点是否与车身平行"

    rx_buf = bytearray()
    c63a_stat = {
        "mode": "--",
        "d12_us": 0,
        "d13_us": 0,
        "volt_v": 0.0,
        "min_volt_v": 99.0,
        "batt_latch": False,
        "estop_latch": False,
        "rx_ok": False,
        "debug": "",
    }

    print("\n" + "=" * 78)
    print("  快捷键说明（无需回车，按键即生效）：")
    print("    [w]       : 舵机立即回中归零 (angular.z = 0.00 -> steer_cmd = 0)")
    print("    [a] / [d] : 微调左转 (+0.15) / 微调右转 (-0.15) —— 精测死区与机械限位临界点")
    print("    [1]->[2]->[3] : 左打角分级步进 (+0.60 -> +1.20 -> +1.80 rad/s | -500 -> -1000 -> -1500)")
    print("    [4]->[5]->[6] : 右打角分级步进 (-0.60 -> -1.20 -> -1.80 rad/s | +500 -> +1000 -> +1500)")
    print("    [v]       : 切换悬空微速 linear.x = 0.05 m/s <-> 0.00 m/s")
    print("    [q]       : 舵机回中、速度清零并安全退出")
    print("=" * 78 + "\n")

    stdin_fd = sys.stdin.fileno()
    old_tty = termios.tcgetattr(stdin_fd)
    period = 0.05  # 20 Hz
    max_slew_per_tick = 0.15  # Smoothly ramps 0.6 rad/s over 4 ticks (0.20s) to prevent gear shock

    try:
        tty.setcbreak(stdin_fd)
        next_tick = time.monotonic()

        while rclpy.ok() and not stop_requested:
            now = time.monotonic()

            # 1. Non-blocking keyboard poll
            r_in, _, _ = select.select([stdin_fd], [], [], 0.0)
            if r_in:
                ch = os.read(stdin_fd, 1).decode("utf-8", "ignore").lower()
                last_key_ts = now
                if ch == "q" or ch == "\x03":  # 'q' or Ctrl+C
                    notice = "收到退出指令，正在回中清零..."
                    break
                elif ch == "w" or ch == " ":
                    target_ang = 0.0
                    notice = "回中归零 (0.00 rad/s)"
                elif ch == "a":
                    target_ang = round(min(MAX_ANG_RAD_S, target_ang + 0.15), 2)
                    notice = f"左微调 -> {target_ang:+.2f} rad/s"
                elif ch == "d":
                    target_ang = round(max(-MAX_ANG_RAD_S, target_ang - 0.15), 2)
                    notice = f"右微调 -> {target_ang:+.2f} rad/s"
                elif ch == "1":
                    if target_ang < -0.15:
                        notice = "安全拦截：当前处于右打角，请先按 [w] 回中后再按 [1] 左转！"
                    else:
                        target_ang = 0.60
                        notice = "左打角 1 级 (+0.60 rad/s | steer=-500)"
                elif ch == "2":
                    if target_ang < 0.45:
                        notice = "安全拦截：禁止跨级跳变！请先按 [1] 到 +0.60 后再按 [2]！"
                    else:
                        target_ang = 1.20
                        notice = "左打角 2 级 (+1.20 rad/s | steer=-1000)"
                elif ch == "3":
                    if target_ang < 1.05:
                        notice = "安全拦截：禁止直接打满！请按 [1] -> [2] -> [3] 逐级推进！"
                    else:
                        target_ang = 1.80
                        notice = "左打角 3 级满量程 (+1.80 rad/s | steer=-1500) — 请听是否有滋滋堵转声！"
                elif ch == "4":
                    if target_ang > 0.15:
                        notice = "安全拦截：当前处于左打角，请先按 [w] 回中后再按 [4] 右转！"
                    else:
                        target_ang = -0.60
                        notice = "右打角 1 级 (-0.60 rad/s | steer=+500)"
                elif ch == "5":
                    if target_ang > -0.45:
                        notice = "安全拦截：禁止跨级跳变！请先按 [4] 到 -0.60 后再按 [5]！"
                    else:
                        target_ang = -1.20
                        notice = "右打角 2 级 (-1.20 rad/s | steer=+1000)"
                elif ch == "6":
                    if target_ang > -1.05:
                        notice = "安全拦截：禁止直接打满！请按 [4] -> [5] -> [6] 逐级推进！"
                    else:
                        target_ang = -1.80
                        notice = "右打角 3 级满量程 (-1.80 rad/s | steer=+1500) — 请听是否有滋滋堵转声！"
                elif ch == "v":
                    target_lin = MICRO_VX_M_S if target_lin == 0.0 else 0.0
                    notice = f"切换悬空微速 linear.x = {target_lin:.2f} m/s"

            # 2. Safety idle auto-center timeout
            if args.idle_timeout > 0 and (now - last_key_ts) > args.idle_timeout and (target_ang != 0.0 or target_lin != 0.0):
                target_ang = 0.0
                target_lin = 0.0
                notice = f"空闲超 {args.idle_timeout:.0f}s 自动回中保护 (防舵机长时间堵转发热)"

            # 3. Read C63A live telemetry if direct UART is active
            if fd is not None:
                r_ser, _, _ = select.select([fd], [], [], 0.0)
                if r_ser:
                    try:
                        chunk = os.read(fd, 512)
                        if chunk:
                            rx_buf.extend(chunk)
                            for ev in parse_c63a_rx(rx_buf):
                                if ev["kind"] == "status":
                                    c63a_stat["rx_ok"] = True
                                    c63a_stat["mode"] = ev["mode"]
                                    c63a_stat["d12_us"] = ev["d12_us"]
                                    c63a_stat["d13_us"] = ev["d13_us"]
                                    c63a_stat["volt_v"] = ev["volt_v"]
                                    if ev["volt_v"] > 3.0:
                                        c63a_stat["min_volt_v"] = min(c63a_stat["min_volt_v"], ev["volt_v"])
                                    c63a_stat["batt_latch"] = ev["batt_latch"]
                                    c63a_stat["estop_latch"] = ev["estop_latch"]
                                elif ev["kind"] == "debug":
                                    c63a_stat["debug"] = ev["text"]
                    except BlockingIOError:
                        pass
                    except OSError:
                        pass

            # 4. 20 Hz control tick
            if now >= next_tick:
                next_tick = now + period
                diff = target_ang - actual_ang
                if abs(diff) <= max_slew_per_tick:
                    actual_ang = target_ang
                else:
                    actual_ang += max_slew_per_tick if diff > 0 else -max_slew_per_tick
                actual_ang = round(actual_ang, 3)

                # Publish ROS 2 /cmd_vel
                tw = Twist()
                tw.linear.x = float(target_lin)
                tw.angular.z = float(actual_ang)
                pub_cmd.publish(tw)
                rclpy.spin_once(node, timeout_sec=0.0)

                # Send C63A 11B frame if direct UART active
                steer_cmd = ang_to_c63a_steer(actual_ang)
                vx_cmd = MICRO_VX_C63A if target_lin > 0.0 else 0
                tx_hex = "--"
                if fd is not None:
                    frame = build_c63a_frame(0x00, 0x00, vx_cmd, steer_cmd)
                    tx_hex = frame.hex(" ").upper()
                    try:
                        os.write(fd, frame)
                    except OSError:
                        pass

                # Live single-line HUD
                dir_tag = "回中" if abs(actual_ang) < 1e-3 else ("左转" if actual_ang > 0 else "右转")
                if fd is not None and c63a_stat["rx_ok"]:
                    vmin = c63a_stat["min_volt_v"] if c63a_stat["min_volt_v"] < 90 else c63a_stat["volt_v"]
                    latch_str = " [欠压锁存!]" if c63a_stat["batt_latch"] else ""
                    telem = (
                        f"MCU:{c63a_stat['mode']} D12={c63a_stat['d12_us']}us "
                        f"V={c63a_stat['volt_v']:.2f}V(最低{vmin:.2f}V){latch_str}"
                    )
                elif fd is not None:
                    telem = f"TX={tx_hex} (等待MCU回传...)"
                else:
                    subs_now = node.count_subscribers("/cmd_vel")
                    telem = f"ROS2 /cmd_vel subs={subs_now}"

                line = (
                    f"\r\033[K[{dir_tag}] v={target_lin:.2f} w={actual_ang:+.2f}(目标{target_ang:+.2f}) "
                    f"steer={steer_cmd:+5d} | {telem} | {notice}"
                )
                sys.stdout.write(line[:155])
                sys.stdout.flush()

            time.sleep(0.008)

    finally:
        termios.tcsetattr(stdin_fd, termios.TCSADRAIN, old_tty)
        print("\n\n[SAFE STOP] 正在连续发送 5 帧回中零速指令确保停稳...")
        zero_tw = Twist()
        zero_auto = build_c63a_frame(0x00, 0x00, 0, 0)
        safe_rel = build_c63a_frame(0x01, 0x01, 0, 0)
        for _ in range(5):
            try:
                pub_cmd.publish(zero_tw)
                rclpy.spin_once(node, timeout_sec=0.0)
            except Exception:
                pass
            if fd is not None:
                try:
                    os.write(fd, zero_auto)
                except Exception:
                    pass
            time.sleep(0.05)

        if fd is not None:
            for _ in range(2):
                try:
                    os.write(fd, safe_rel)
                except Exception:
                    pass
                time.sleep(0.03)
            try:
                os.close(fd)
            except Exception:
                pass
            if borrowed_web_port:
                print(f"[INFO] 正在将串口 {args.port} 归还给 :8080 Web 控制台...")
                set_web_console_uart_port(args.port, args.baud)

        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        print("[DONE] 舵机已回中、速度已归零，安全退出完毕。")


if __name__ == "__main__":
    main()
