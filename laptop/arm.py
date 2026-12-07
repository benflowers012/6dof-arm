"""Drive the arm from an Xbox controller. Run: python arm.py [--port COM5] [--dry-run] [--no-browser]"""
import argparse
import json
import os
import sys
import time
import webbrowser
from collections import deque
from pathlib import Path

os.environ.setdefault("SDL_JOYSTICK_ALLOW_BACKGROUND_EVENTS", "1")  # no window needed
os.environ.setdefault("PYGAME_HIDE_SUPPORT_PROMPT", "1")
import pygame  # noqa: E402
import serial  # noqa: E402
import serial.tools.list_ports  # noqa: E402

from arm_core import (MotorLimiter, Player, Recorder, any_active, clamp_pose, format_pose, home_pose,  # noqa: E402
                      latest_recording, load_program, parse_limits, parse_pose, save_recording,
                      step_teleop)
from dashboard import serve  # noqa: E402

# ===== Controller mapping (SDL2 Xbox layout on Windows; change if a control does the wrong thing) =====
AXIS_LT, AXIS_RT = 4, 5
BTN_A, BTN_B, BTN_X, BTN_Y, BTN_LB, BTN_RB, BTN_BACK, BTN_START = 0, 1, 2, 3, 4, 5, 6, 7
INVERT = [False, False, False, False, False, False]  # flip a joint if its control moves it backwards
# Per-joint max speed in deg/s (Joint 1 removed; gentle 35 deg/s on DSServo 40kg bicep/elbow on ch 2).
JOINT_SPEEDS = [60.0, 0.0, 35.0, 60.0, 60.0, 60.0]
# Disabled/removed servo channels (never commanded to move; stays at home in serial packets).
DISABLED_JOINTS = {1}
# At most this many motors can move simultaneously (matches MAX_MOVING in arm.ino).
MAX_ACTIVE_MOTORS = 2
# 360° continuous-rotation joints: {joint_index: speed_offset (1..90 from home=90 stop)}.
# Joint 0 (Base) is the HobbyPark 35kg 360° continuous servo; tune 30 up/down for faster/slower rotation.
CONTINUOUS_SPEED = {0: 30}
# Same as the firmware's starting values; used only with --dry-run.
DRY_LIMITS = [(0, 180, 90), (20, 160, 90), (20, 160, 90), (20, 160, 90), (0, 180, 90), (20, 160, 90)]
# =====================================================================================================

HERE = Path(__file__).parent
FLIP = HERE / "programs" / "flip.json"
RECORDINGS = HERE / "recordings"
JOINT_NAMES = ["Base", "Shoulder", "Bicep / Elbow", "Wrist", "Claw rotate", "Claw grip"]
AXIS_NAMES = {"LT": AXIS_LT, "RT": AXIS_RT}
BUTTON_NAMES = {"A": BTN_A, "B": BTN_B, "X": BTN_X, "Y": BTN_Y, "LB": BTN_LB, "RB": BTN_RB,
                "View": BTN_BACK, "Menu": BTN_START}
LOG = deque(maxlen=200)  # shown on the dashboard
ERRORS = deque(maxlen=200)  # error-only feed shown on the dashboard


def log(msg: str):
    print(msg)
    LOG.append(f"{time.strftime('%H:%M:%S')}  {msg}")


def log_error(msg: str):
    ts = time.strftime("%H:%M:%S")
    print(f"ERROR: {msg}", file=sys.stderr)
    LOG.append(f"{ts}  ERROR: {msg}")
    ERRORS.append(f"{ts}  {msg}")


def find_port() -> str:
    ports = list(serial.tools.list_ports.comports())
    for p in ports:
        if "Arduino" in (p.description or "") or "CH340" in (p.description or "") or p.vid == 0x2341:
            return p.device
    if ports:
        return ports[0].device
    sys.exit("No serial port found. Is the Uno plugged in?")


class Link:
    def __init__(self, port: str):
        self.ser = serial.Serial()
        self.ser.port, self.ser.baudrate, self.ser.timeout = port, 115200, 0.2
        # DTR off: don't reset the Uno, so it keeps holding its pose instead of snapping to home.
        self.ser.dtr = False
        self.ser.open()
        self.limits = self.start_pose = None
        deadline = time.monotonic() + 5
        next_ask = 0.0
        while time.monotonic() < deadline and not (self.limits and self.start_pose):
            if time.monotonic() >= next_ask:  # re-ask in case the Uno was still booting
                self.ser.write(b"?\n")
                next_ask = time.monotonic() + 0.5
            line = self.ser.readline().decode(errors="ignore").strip()
            try:
                if line.startswith("LIMITS"):
                    self.limits = parse_limits(line)
                elif line.startswith("POSE"):
                    self.start_pose = parse_pose(line)
                elif line.startswith("ERR"):
                    log_error(f"Uno: {line}")
            except ValueError:
                pass
        if not (self.limits and self.start_pose):
            sys.exit("Uno didn't answer with LIMITS/POSE — is arm.ino uploaded? Wrong port? Try --port.")
        self._rx = ""
        print(f"Connected on {port}. Limits: {self.limits}")

    def send(self, pose):
        try:
            self.ser.write(format_pose(pose).encode())
        except serial.SerialException as e:
            log_error(f"Lost the USB connection to the Uno ({e}) — arm will freeze.")
            sys.exit("Lost the USB connection to the Uno — arm will freeze.")

    def poll_incoming(self):
        waiting = getattr(self.ser, "in_waiting", 0)
        if not waiting:
            return
        try:
            chunk = self.ser.read(waiting).decode(errors="ignore")
        except serial.SerialException as e:
            log_error(f"Serial read error: {e}")
            return
        self._rx += chunk
        while "\n" in self._rx:
            line, self._rx = self._rx.split("\n", 1)
            line = line.strip()
            if not line:
                continue
            if line.startswith("ERR"):
                log_error(f"Uno: {line}")
            elif line == "READY":
                log_error("Uno reset unexpectedly (check power/USB)")


class DryLink:
    limits = DRY_LIMITS
    start_pose = home_pose(DRY_LIMITS)

    def __init__(self):
        self.n = 0

    def send(self, pose):
        if self.n % 25 == 0:
            print(format_pose(pose), end="")
        self.n += 1

    def poll_incoming(self):
        pass


def trig(v: float) -> float:
    return (v + 1) / 2  # triggers rest at -1, fully pressed at +1


def dpad(js) -> tuple[int, int]:
    return js.get_hat(0) if js.get_numhats() > 0 else (0, 0)


def read_speeds(js) -> list[float]:
    dx, dy = dpad(js)
    raw = [
        float(dx),                                                # 0 Base: D-pad Left / Right
        float(dy),                                                # 1 Shoulder (disabled/removed)
        float(js.get_button(BTN_Y) - js.get_button(BTN_A)),       # 2 Bicep / Elbow: Y (up) / A (down)
        float(js.get_button(BTN_B) - js.get_button(BTN_X)),       # 3 Wrist: B (right) / X (left)
        float(js.get_button(BTN_RB) - js.get_button(BTN_LB)),     # 4 Claw rotate: RB / LB
        trig(js.get_axis(AXIS_RT)) - trig(js.get_axis(AXIS_LT)),  # 5 Claw grip: RT / LT
    ]
    return [0.0 if i in DISABLED_JOINTS else s for i, s in enumerate(raw)]


def open_controller():
    pygame.init()
    deadline = time.monotonic() + 1
    while pygame.joystick.get_count() == 0 and time.monotonic() < deadline:
        pygame.event.pump()
        time.sleep(0.05)
    if pygame.joystick.get_count() == 0:
        sys.exit("No controller found.")
    js = pygame.joystick.Joystick(0)
    print(f"Controller: {js.get_name()}")
    return js


def main():
    ap = argparse.ArgumentParser(description=__doc__)
    ap.add_argument("--port", help="serial port, e.g. COM5 (default: auto-detect)")
    ap.add_argument("--dry-run", action="store_true", help="no arm; print the poses instead")
    ap.add_argument("--no-browser", action="store_true", help="don't open the dashboard automatically")
    args = ap.parse_args()

    js = open_controller()
    port = "dry-run" if args.dry_run else (args.port or find_port())
    link = DryLink() if args.dry_run else Link(port)
    limits = link.limits
    pose = clamp_pose(link.start_pose, limits)  # start where the arm already is: no jump
    for i in CONTINUOUS_SPEED:
        pose[i] = limits[i][2]  # always start 360° continuous servos stopped (at home=90)
    player = play_start = recorder = None
    limiter = MotorLimiter(max_active=MAX_ACTIVE_MOTORS)
    label = ""
    clock = pygame.time.Clock()
    t0 = last = time.monotonic()
    hz = 50.0
    latest = [{}]  # the dashboard thread reads latest[0]; swapped whole each tick
    _, url = serve(lambda: latest[0])
    log(f"Dashboard: {url}")
    if not args.no_browser:
        webbrowser.open(url)
    log("D-pad L/R=Base  Y/A=Bicep/Elbow  X/B=Wrist  LB/RB=Rotate  LT/RT=Grip  Menu=home  View=print pose  Ctrl+C=quit")

    def stop_continuous(p):
        out = list(p)
        for i in CONTINUOUS_SPEED:
            out[i] = limits[i][2]
        return out

    def play(frames, name):
        nonlocal player, play_start, label
        player, play_start, label = Player(frames, start_pose=stop_continuous(pose)), time.monotonic(), name
        log(f"playing {name}")

    try:
        while True:
            now = time.monotonic()
            dt, last = now - last, now
            if dt > 0:
                hz = 0.9 * hz + 0.1 / dt
            for ev in pygame.event.get():
                if ev.type == pygame.JOYDEVICEREMOVED:
                    link.send(stop_continuous(pose))
                    log_error("Controller unplugged — stopping. Arm will freeze.")
                    sys.exit("Controller unplugged — stopping. Arm will freeze.")
                if ev.type != pygame.JOYBUTTONDOWN:
                    continue
                if ev.button == BTN_START:
                    play([{"t": 0, "pose": home_pose(limits)}], "home")
                elif ev.button == BTN_BACK:
                    log("pose: " + json.dumps([round(a) for a in pose]))

            dx, dy = dpad(js)
            speeds = limiter.apply(read_speeds(js))
            if player is not None:
                if any_active(speeds):
                    player = None
                    log("stopped (control pressed)")
                else:
                    pose = player.pose_at(now - play_start)
                    if player.done(now - play_start):
                        player = None
                        log(f"done: {label}")
            if player is None:
                pose = step_teleop(pose, speeds, dt, limits, INVERT,
                                   max_speed=JOINT_SPEEDS, continuous=CONTINUOUS_SPEED)
            pose = clamp_pose(pose, limits)
            if recorder is not None:
                recorder.sample(now, pose)
            link.send(pose)
            link.poll_incoming()

            latest[0] = {
                "port": port,
                "controller": js.get_name(),
                "hz": round(hz),
                "uptime": f"{int(now - t0) // 60}:{int(now - t0) % 60:02d}",
                "mode": "playing" if player else ("recording" if recorder else "teleop"),
                "program": label if player else None,
                "progress": [now - play_start, player.frames[-1]["t"]] if player else None,
                "recording": len(recorder.frames) if recorder else None,
                "sent": format_pose(pose).strip(),
                "joints": [
                    {"name": n, "angle": a, "min": lo, "max": hi, "home": h, "speed": s,
                     "continuous": idx in CONTINUOUS_SPEED, "disabled": idx in DISABLED_JOINTS}
                    for idx, (n, a, (lo, hi, h), s) in enumerate(zip(JOINT_NAMES, pose, limits, speeds))
                ],
                "axes": [{"name": n, "value": trig(js.get_axis(i)) if n in ("LT", "RT") else js.get_axis(i)}
                         for n, i in AXIS_NAMES.items()],  # triggers shown 0 (released) .. 1 (pressed)
                "buttons": [
                    {"name": "D-Up", "pressed": dy > 0},
                    {"name": "D-Down", "pressed": dy < 0},
                    {"name": "D-Left", "pressed": dx < 0},
                    {"name": "D-Right", "pressed": dx > 0},
                ] + [{"name": n, "pressed": bool(js.get_button(i))} for n, i in BUTTON_NAMES.items()],
                "log": list(LOG),
                "errors": list(ERRORS),
            }
            clock.tick(50)
    except KeyboardInterrupt:
        try:
            link.send(stop_continuous(pose))
        except SystemExit:
            pass
        raise


if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("\nbye")
