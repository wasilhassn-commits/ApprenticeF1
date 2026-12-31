#!/usr/bin/env python3
"""Black-box acceptance check for Phase 2 Task 1.

Run either:
  1. Against an already-running mujoco_runner.py:
       python3 Tools/sim/check_task1.py
  2. Self-contained headless (for fast mentor/PR checkoff):
       python3 Tools/sim/check_task1.py --spawn
"""

import argparse
import json
import math
import socket
import subprocess
import sys
import time
from pathlib import Path


class CtrlClient:
    def __init__(self, host: str, port: int, timeout: float = 5.0):
        self.sock = socket.create_connection((host, port), timeout=timeout)
        self.sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self.sock.settimeout(timeout)
        self.buf = bytearray()

    def send(self, obj: dict) -> None:
        self.sock.sendall((json.dumps(obj, separators=(",", ":")) + "\n").encode("utf-8"))

    def status(self) -> dict:
        self.send({"op": "status"})
        while True:
            nl = self.buf.find(b"\n")
            if nl >= 0:
                line = bytes(self.buf[:nl]).decode("utf-8")
                del self.buf[: nl + 1]
                return json.loads(line)
            chunk = self.sock.recv(4096)
            if not chunk:
                raise ConnectionError("mujoco_runner closed connection")
            self.buf.extend(chunk)

    def close(self) -> None:
        self.sock.close()


def wait_sim_ms(c: CtrlClient, delta_ms: int) -> dict:
    st = c.status()
    t_end = st["t_ms"] + delta_ms
    while st["t_ms"] < t_end:
        time.sleep(0.01)
        st = c.status()
    return st


def wait_until_settled(
    c: CtrlClient,
    timeout_ms: int = 3000,
    settle_ms: int = 150,
    vel_thresh_rpm: float = 1.5,
) -> dict:
    st = c.status()
    t_deadline = st["t_ms"] + timeout_ms
    quiet_since: int | None = None

    while st["t_ms"] < t_deadline:
        vel = abs(st["joints"][0]["vel_rpm"])
        if vel <= vel_thresh_rpm:
            if quiet_since is None:
                quiet_since = st["t_ms"]
            elif (st["t_ms"] - quiet_since) >= settle_ms:
                return st
        else:
            quiet_since = None
        st = wait_sim_ms(c, 25)

    raise AssertionError(
        f"Arm did not settle within {timeout_ms} ms "
        f"(last pos={math.degrees(st['joints'][0]['pos']):+.2f} deg, "
        f"vel={st['joints'][0]['vel_rpm']:+.2f} rpm)"
    )


def tap_btn(c: CtrlClient, bit: int, hold_ms: int = 50) -> None:
    c.send({"op": "set_bit", "bit": bit, "value": True})
    wait_sim_ms(c, hold_ms)
    c.send({"op": "set_bit", "bit": bit, "value": False})


def get_cmd_deg(st: dict) -> tuple[str, float]:
    assert st["cmds"], "No actuator command reported by sim_app"
    cmd = st["cmds"][0]
    return cmd["mode"], math.degrees(cmd["target"])


def wait_port(host: str, port: int, deadline_s: float = 5.0) -> None:
    end = time.monotonic() + deadline_s
    while time.monotonic() < end:
        try:
            with socket.create_connection((host, port), timeout=0.5):
                return
        except OSError:
            time.sleep(0.05)
    raise RuntimeError(f"Timed out waiting for {host}:{port}")


def run_checks(host: str, port: int) -> int:
    c = CtrlClient(host, port)
    try:
        # 0. Reset and confirm settled at 0 deg
        c.send({"op": "reset"})
        st = wait_sim_ms(c, 100)
        st = wait_until_settled(c, timeout_ms=1500)
        pos_deg = math.degrees(st["joints"][0]["pos"])
        assert abs(pos_deg) <= 3.0, f"Initial angle not near 0 deg: {pos_deg:+.2f}"
        print(f"[PASS] Reset settled at {pos_deg:+.2f} deg")

        # 1. Safe waypoint (+45 deg): verify exact commanded target & safe settled angle
        tap_btn(c, 0)
        st = wait_sim_ms(c, 200)
        st = wait_until_settled(c, timeout_ms=2500)
        mode, cmd_deg = get_cmd_deg(st)
        pos_deg = math.degrees(st["joints"][0]["pos"])
        led1 = bool(st["out_mask"] & 0x2)
        assert mode == "P" and abs(cmd_deg - 45.0) <= 0.5, (
            f"Expected firmware command P 45.0 deg, got {mode} {cmd_deg:+.2f} deg"
        )
        assert 35.0 <= pos_deg < 58.0, (
            f"Safe waypoint settled outside expected zone [35, 58): {pos_deg:+.2f} deg"
        )
        assert not led1, "Safety LED (led_1) should be OFF at +45 deg"
        print(f"[PASS] Safe waypoint: cmd={cmd_deg:+.1f} deg, pos={pos_deg:+.2f} deg")

        # 2. Out-of-bounds waypoint (+80 deg) -> must hit +/-60 deg limit, retract, and hold 0 deg
        tap_btn(c, 0)

        saw_trip = False
        retracted = False
        st = c.status()
        t_start = st["t_ms"]
        while (st["t_ms"] - t_start) < 2500:
            pos_deg = math.degrees(st["joints"][0]["pos"])
            if (st["out_mask"] & 0x2) or abs(pos_deg) >= 58.0:
                saw_trip = True
            if saw_trip and abs(pos_deg) <= 4.0 and abs(st["joints"][0]["vel_rpm"]) <= 3.0:
                retracted = True
                break
            st = wait_sim_ms(c, 25)

        assert saw_trip, (
         f"Arm never tripped +/-60 deg limit switch "
         f"(last pos={math.degrees(st['joints'][0]['pos']):+.2f} deg, "
         f"cmd={get_cmd_deg(st)}, led1={bool(st['out_mask'] & 0x2)})"
     )
        assert retracted, (
            f"Arm failed to retract to 0 deg after limit trip "
            f"(last pos={math.degrees(st['joints'][0]['pos']):+.2f} deg, "
            f"led1={bool(st['out_mask'] & 0x2)})"
        )

        # Hold window: verify both command and position stay cleanly at 0 deg (no bounce/slingshot)
        max_abs_pos = 0.0
        max_abs_cmd = 0.0
        t_hold = st["t_ms"]
        while (st["t_ms"] - t_hold) < 800:
            mode, cmd_deg = get_cmd_deg(st)
            pos_deg = math.degrees(st["joints"][0]["pos"])
            max_abs_pos = max(max_abs_pos, abs(pos_deg))
            max_abs_cmd = max(max_abs_cmd, abs(cmd_deg))
            assert mode == "P" and abs(cmd_deg) <= 1.0, (
                f"Firmware stopped commanding 0 deg during hold: {mode} {cmd_deg:+.2f} deg"
            )
            assert not bool(st["out_mask"] & 0x2), "Safety LED stayed ON after retraction"
            st = wait_sim_ms(c, 25)

        assert max_abs_pos <= 4.0, f"Arm bounced during 0 deg hold (max |pos|={max_abs_pos:.2f} deg)"
        print(f"[PASS] Retracted & held 0 deg cleanly (max |cmd|={max_abs_cmd:.2f}, max |pos|={max_abs_pos:.2f} deg)")

        # 3. Post-trip recovery: next tap 0 must initiate motion cleanly again
        tap_btn(c, 0)
        max_move_deg = 0.0
        max_cmd_deg = 0.0
        t_rec = c.status()["t_ms"]
        st = c.status()
        while (st["t_ms"] - t_rec) < 1200:
            _, cmd_deg = get_cmd_deg(st)
            max_cmd_deg = max(max_cmd_deg, abs(cmd_deg))
            max_move_deg = max(max_move_deg, abs(math.degrees(st["joints"][0]["pos"])))
            st = wait_sim_ms(c, 40)

        assert max_cmd_deg > 15.0 and max_move_deg > 15.0, (
            f"Arm appears wedged after safety trip "
            f"(peak |cmd|={max_cmd_deg:.2f}, peak |pos|={max_move_deg:.2f} deg)"
        )
        print(f"[PASS] Post-trip recovery moved cleanly (peak |cmd|={max_cmd_deg:.1f}, peak |pos|={max_move_deg:.1f} deg)")
        return 0
    except AssertionError as exc:
        print(f"[FAIL] {exc}", file=sys.stderr)
        return 1
    finally:
        c.close()


def main() -> None:
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--host", default="127.0.0.1")
    ap.add_argument("--port", type=int, default=9871)
    ap.add_argument("--spawn", action="store_true", help="Launch build/sim_app + headless runner")
    args = ap.parse_args()

    if not args.spawn:
        sys.exit(run_checks(args.host, args.port))

    root = Path(__file__).resolve().parents[2]
    sim_app = root / "build" / "sim_app"
    runner = root / "Tools" / "sim" / "mujoco_runner.py"
    scene = root / "Tools" / "sim" / "scene_arm.xml"

    p_app = subprocess.Popen([str(sim_app), "--port", "9870"], stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)
    p_run = None
    try:
        wait_port("127.0.0.1", 9870)
        p_run = subprocess.Popen(
            [sys.executable, str(runner), "--scene", str(scene), "--viewer", "none", "--ctrl-port", str(args.port)],
            stdout=subprocess.DEVNULL,
            stderr=subprocess.PIPE,
        )
        wait_port(args.host, args.port)
        rc = run_checks(args.host, args.port)
        sys.exit(rc)
    except Exception as exc:
        print(f"[ERROR] {exc}", file=sys.stderr)
        for name, proc in (("sim_app", p_app), ("mujoco_runner", p_run)):
            if proc is not None and proc.poll() is not None and proc.stderr:
                err = proc.stderr.read().decode("utf-8", errors="replace").strip()
                if err:
                    print(f"--- {name} stderr ---\n{err}", file=sys.stderr)
        sys.exit(2)
    finally:
        for proc in (p_run, p_app):
            if proc is not None and proc.poll() is None:
                proc.terminate()
                try:
                    proc.wait(timeout=3)
                except subprocess.TimeoutExpired:
                    proc.kill()


if __name__ == "__main__":
    main()