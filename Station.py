"""
=============================================================
  STATION.PY  (hold-to-move, ramp 127 -> 200, idle-silent)
  + SYS controls:
      Share button           -> soft-restart Pi receiver service
      Option button (2s hold)-> full Pi reboot

  Motors only actuate while a movement input is held.
  When nothing is pressed, Station sends NOTHING.
  Nano's 500 ms failsafe auto-stops motors when idle.

  Install: pip install pygame websockets
=============================================================
"""

import socket
import asyncio
import threading
import websockets
import pygame
import time

# --- NETWORK / TIMING -----------------------------------------
RPI_IP          = "127.0.0.1"
UDP_PORT        = 65432
SENSOR_UDP_PORT = 65433
WEBSOCKET_PORT  = 8765
DEADZONE        = 0.10
TICK_RATE       = 60
MOTOR_TICK_HZ   = 30
OPTION_HOLD_SEC = 2.0        # how long to hold Option to trigger reboot
# --------------------------------------------------------------

# --- PS4 BUTTON INDICES (as observed on this laptop) ----------
BTN_CIRCLE     = 1
BTN_SQUARE     = 2
BTN_TRIANGLE   = 3
BTN_SHARE      = 4
BTN_OPTION     = 6
BTN_L1         = 9
BTN_R1         = 10
BTN_DPAD_UP    = 11
BTN_DPAD_DOWN  = 12
BTN_DPAD_LEFT  = 13
BTN_DPAD_RIGHT = 14

# --- PS4 AXIS INDICES -----------------------------------------
AXIS_LX = 0
AXIS_LY = 1
AXIS_L2 = 4
AXIS_R2 = 5
# --------------------------------------------------------------

# =============================================================
#   SPEED RAMP
# =============================================================
SPEED_MIN     = 127
SPEED_MAX     = 200
RAMP_SECONDS  = 1.0

# =============================================================
#   PER-MOVEMENT MOTOR MIX
#   Edit freely. Each row = [M1, M2, M3, M4, M5, M6].
# =============================================================
MIX = {
    "FORWARD":  [+1.0, +1.0, +1.0, +1.0,  0.0,  0.0],
    "BACKWARD": [-1.0, -1.0, -1.0, -1.0,  0.0,  0.0],
    "ASCEND":   [ 0.0,  0.0,  0.0,  0.0, +1.0, +1.0],
    "DESCEND":  [ 0.0,  0.0,  0.0,  0.0, -1.0, -1.0],
    "YAW":      [+1.0, -1.0, +1.0, -1.0,  0.0,  0.0],
    "PITCH":    [ 0.0,  0.0,  0.0,  0.0, +1.0, -1.0],
}

NUM_MOTORS = 6

# --- NETWORK --------------------------------------------------
cmd_sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)

def send(msg: str):
    cmd_sock.sendto(msg.encode(), (RPI_IP, UDP_PORT))
    print(f"  >> {msg}")

# --- CONTROLLER -----------------------------------------------
pygame.init()
pygame.joystick.init()
if pygame.joystick.get_count() == 0:
    print("No controller detected! Plug in PS4 controller and try again.")
    exit()

joy = pygame.joystick.Joystick(0)
joy.init()
print(f"Controller: {joy.get_name()}")
print(f"Sending to Pi at {RPI_IP}:{UDP_PORT}")
print("-" * 50)

def raw_axis(index):
    if index >= joy.get_numaxes():
        return 0.0
    raw = joy.get_axis(index)
    return raw if abs(raw) > DEADZONE else 0.0

def raw_trigger(index):
    raw = joy.get_axis(index) if index < joy.get_numaxes() else -1
    return (raw + 1) / 2.0

def clamp(v, lo, hi):
    return max(lo, min(hi, v))

# =============================================================
#   RAMP ENGINE
# =============================================================
ramps = {
    "FORWARD":  {"start": None},
    "BACKWARD": {"start": None},
    "ASCEND":   {"start": None},
    "DESCEND":  {"start": None},
    "YAW":      {"start": None},
    "PITCH":    {"start": None},
}

def channel_value(name: str, raw: float) -> float:
    active = abs(raw) > 0.0
    state  = ramps[name]

    if not active:
        state["start"] = None
        return 0.0

    if state["start"] is None:
        state["start"] = time.time()

    elapsed = time.time() - state["start"]
    t = clamp(elapsed / RAMP_SECONDS, 0.0, 1.0)
    magnitude = SPEED_MIN + (SPEED_MAX - SPEED_MIN) * t
    magnitude *= abs(raw)

    sign = 1.0 if raw >= 0 else -1.0
    return sign * magnitude

# =============================================================
#   DIGITAL BUTTON STATE
# =============================================================
btn_state = {"R1": False, "L1": False}

# =============================================================
#   MOTOR FRAME ASSEMBLY
# =============================================================
last_frame_sent   = None
last_send_time    = 0.0
idle_stop_pending = False

def compute_motor_frame():
    r2 = raw_trigger(AXIS_R2)
    l2 = raw_trigger(AXIS_L2)
    r1 = 1.0 if btn_state["R1"] else 0.0
    l1 = 1.0 if btn_state["L1"] else 0.0
    lx = raw_axis(AXIS_LX)
    ly = -raw_axis(AXIS_LY)

    vals = {
        "FORWARD":  channel_value("FORWARD",  r2),
        "BACKWARD": channel_value("BACKWARD", l2),
        "ASCEND":   channel_value("ASCEND",   r1),
        "DESCEND":  channel_value("DESCEND",  l1),
        "YAW":      channel_value("YAW",      lx),
        "PITCH":    channel_value("PITCH",    ly),
    }

    any_active = any(abs(v) > 0.0 for v in vals.values())

    frame = [0.0] * NUM_MOTORS
    for name, magnitude in vals.items():
        if magnitude == 0.0:
            continue
        row = MIX[name]
        for i in range(NUM_MOTORS):
            frame[i] += row[i] * magnitude

    frame = [int(round(clamp(v, -255, 255))) for v in frame]
    return frame, any_active

def maybe_send_motors():
    global last_frame_sent, last_send_time, idle_stop_pending

    frame, any_active = compute_motor_frame()
    now = time.time()
    min_interval = 1.0 / MOTOR_TICK_HZ

    if any_active:
        changed = frame != last_frame_sent
        if changed or (now - last_send_time) >= min_interval:
            send("COM3:M:" + ",".join(str(v) for v in frame))
            last_frame_sent   = frame
            last_send_time    = now
            idle_stop_pending = True
    else:
        if idle_stop_pending:
            zeros = [0] * NUM_MOTORS
            send("COM3:M:" + ",".join(str(v) for v in zeros))
            last_frame_sent   = zeros
            last_send_time    = now
            idle_stop_pending = False

# =============================================================
#   GRIPPER / SERVO
# =============================================================
active_gripper = 1

def servo_cmd(servo_id: int, direction: str):
    send(f"COM4:S:{servo_id}:{direction}")

def handle_gripper_open():
    sid = 3 if active_gripper == 3 else 1
    servo_cmd(sid, "R")

def handle_gripper_close():
    sid = 3 if active_gripper == 3 else 1
    servo_cmd(sid, "L")

def handle_gripper_rotate_right():
    if active_gripper != 3:
        servo_cmd(2, "R")

def handle_gripper_rotate_left():
    if active_gripper != 3:
        servo_cmd(2, "L")

def toggle_gripper():
    global active_gripper
    active_gripper = 3 if active_gripper != 3 else 1
    send("COM4:SWITCH")
    print(f"Active gripper: {active_gripper}")

# =============================================================
#   SYSTEM CONTROLS
#      SYS:RESTART -> Pi restarts the receiver service (fast, ~2s)
#      SYS:REBOOT  -> Pi reboots entire system (slow, ~30s)
# =============================================================
option_pressed_at = None    # timestamp or None

def sys_restart_receiver():
    send("SYS:RESTART")
    print("!! Soft-restart sent to Pi receiver")

def sys_reboot_pi():
    send("SYS:REBOOT")
    print("!! FULL REBOOT sent to Pi — wait ~30s")

# =============================================================
#   WEBSOCKET SERVER
# =============================================================
connected_clients = set()
ws_loop = None

async def ws_handler(websocket):
    connected_clients.add(websocket)
    print(f"Dashboard connected ({len(connected_clients)} clients)")
    try:
        await websocket.wait_closed()
    finally:
        connected_clients.discard(websocket)

async def broadcast(message: str):
    if connected_clients:
        await asyncio.gather(
            *[ws.send(message) for ws in list(connected_clients)],
            return_exceptions=True
        )

def broadcast_from_thread(message: str):
    if ws_loop:
        asyncio.run_coroutine_threadsafe(broadcast(message), ws_loop)

async def run_websocket_server():
    global ws_loop
    ws_loop = asyncio.get_running_loop()
    async with websockets.serve(ws_handler, "localhost", WEBSOCKET_PORT):
        print(f"WebSocket server on ws://localhost:{WEBSOCKET_PORT}")
        await asyncio.Future()

def websocket_thread():
    asyncio.run(run_websocket_server())

# =============================================================
#   SENSOR UDP LISTENER
# =============================================================
def sensor_listener_thread():
    s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    s.bind(("0.0.0.0", SENSOR_UDP_PORT))
    print(f"Listening for sensor data on UDP port {SENSOR_UDP_PORT}...")
    while True:
        try:
            data, _ = s.recvfrom(1024)
            message = data.decode("utf-8", errors="ignore").strip()
            print(f"Sensor: {message}")
            broadcast_from_thread(message)
        except Exception as e:
            print(f"Sensor receive error: {e}")

threading.Thread(target=websocket_thread,       daemon=True).start()
threading.Thread(target=sensor_listener_thread, daemon=True).start()

# =============================================================
#   MAIN LOOP
# =============================================================
clock = pygame.time.Clock()

try:
    while True:
        for event in pygame.event.get():
            if event.type == pygame.QUIT:
                raise KeyboardInterrupt

            if event.type == pygame.JOYBUTTONDOWN:
                b = event.button
                if   b == BTN_CIRCLE:     toggle_gripper()
                elif b == BTN_DPAD_UP:    handle_gripper_open()
                elif b == BTN_DPAD_DOWN:  handle_gripper_close()
                elif b == BTN_DPAD_LEFT:  handle_gripper_rotate_left()
                elif b == BTN_DPAD_RIGHT: handle_gripper_rotate_right()
                elif b == BTN_R1:         btn_state["R1"] = True
                elif b == BTN_L1:         btn_state["L1"] = True

                # --- system controls ---
                elif b == BTN_SHARE:
                    sys_restart_receiver()

                elif b == BTN_OPTION:
                    # start long-press timer
                    option_pressed_at = time.time()
                    print(f"Hold Option for {OPTION_HOLD_SEC:.0f}s to REBOOT Pi...")

                # --- leftover from old code (kept, no harm) ---
                elif b == BTN_TRIANGLE:
                    print("Triangle pressed (self-lock unused in idle-silent mode)")
                elif b == BTN_SQUARE:
                    print("Square pressed (boost unused — ramp already handles speed)")

            elif event.type == pygame.JOYBUTTONUP:
                b = event.button
                if   b == BTN_R1: btn_state["R1"] = False
                elif b == BTN_L1: btn_state["L1"] = False
                elif b == BTN_OPTION:
                    # short press — cancel reboot intent
                    if option_pressed_at is not None:
                        held = time.time() - option_pressed_at
                        if held < OPTION_HOLD_SEC:
                            print(f"Option released after {held:.1f}s — reboot cancelled")
                    option_pressed_at = None

        # check long-press of Option
        if option_pressed_at is not None:
            held = time.time() - option_pressed_at
            if held >= OPTION_HOLD_SEC:
                sys_reboot_pi()
                option_pressed_at = None   # fire once

        maybe_send_motors()
        clock.tick(TICK_RATE)

except KeyboardInterrupt:
    print("\nStation stopped.")
    try:
        send("COM3:M:" + ",".join(["0"] * NUM_MOTORS))
    except Exception:
        pass
finally:
    cmd_sock.close()
    pygame.quit()
