from pymavlink import mavutil
import time
import threading

# -------------------- Helpers --------------------

def wait_for_command_ack(master, cmd, timeout=5):
    t0 = time.time()
    while time.time() - t0 < timeout:
        msg = master.recv_match(type='COMMAND_ACK', blocking=False)
        if msg and msg.command == cmd:
            return msg.result
        time.sleep(0.05)
    return None

def is_armed_from_heartbeat(msg):
    if not msg:
        return False
    return bool(msg.base_mode & mavutil.mavlink.MAV_MODE_FLAG_SAFETY_ARMED)

def wait_until_armed(master, timeout=10):
    t0 = time.time()
    while time.time() - t0 < timeout:
        hb = master.recv_match(type='HEARTBEAT', blocking=False)
        if is_armed_from_heartbeat(hb):
            return True
        time.sleep(0.05)
    return False

def clamp(v, lo, hi):
    return max(lo, min(hi, v))

# -------------------- MANUAL_CONTROL pumper --------------------

class ManualControlPumper:
    """
    Continuously sends MANUAL_CONTROL with latest desired sticks.
    Sticks:
      x (roll), y (pitch), r (yaw): -1000..1000 (0 is center)
      z (throttle): 0..1000 (0 is low, 1000 is high)
    """
    def __init__(self, master, freq_hz=20.0):
        self.master = master
        self.freq_hz = freq_hz
        self.lock = threading.Lock()
        self.running = threading.Event()
        self.running.set()
        # default: sticks centered, throttle low
        self._x = 0
        self._y = 0
        self._z = 0
        self._r = 0
        self._buttons = 0
        self.thread = threading.Thread(target=self._loop, daemon=True)
        self.thread.start()

    def _loop(self):
        dt = 1.0 / self.freq_hz
        while self.running.is_set():
            with self.lock:
                x, y, z, r, b = self._x, self._y, self._z, self._r, self._buttons
            self.master.mav.manual_control_send(
                self.master.target_system, x, y, z, r, b
            )
            time.sleep(dt)

    def stop(self):
        self.running.clear()
        self.thread.join(timeout=1.0)
        print("Manual control pumper stopped.")

    def set_sticks(self, *, x=None, y=None, z=None, r=None, buttons=None):
        with self.lock:
            if x is not None: self._x = int(clamp(x, -1000, 1000))
            if y is not None: self._y = int(clamp(y, -1000, 1000))
            if z is not None: self._z = int(clamp(z, 0, 1000))
            if r is not None: self._r = int(clamp(r, -1000, 1000))
            if buttons is not None: self._buttons = int(buttons)
# class

# -------------------- Foreground control funcs --------------------

def _px4_unpack_main_sub_matching(custom_mode_u32: int):
    # Match your working DecodeModeFlags:
    # main_mode = bits 16..23, sub_mode = bits 24..31
    cm = int(custom_mode_u32)
    main_mode = (cm >> 16) & 0xFF
    sub_mode  = (cm >> 24) & 0xFF
    return main_mode, sub_mode
# def

def wait_for_px4_mode(master, want_main, want_sub=0, timeout=5.0):
    """
    Poll HEARTBEAT until PX4 reports the desired (main, sub) mode tuple.
    Uses the same bit layout you're using in DecodeModeFlags.
    """
    t_end = time.time() + timeout
    while time.time() < t_end:
        hb = master.recv_match(type='HEARTBEAT', blocking=False)
        if hb and (hb.base_mode & mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED):
            main_mode, sub_mode = _px4_unpack_main_sub_matching(hb.custom_mode)
            if main_mode == want_main and sub_mode == want_sub:
                print(f"Mode confirmed: main={main_mode}, sub={sub_mode}")
                return True
        time.sleep(0.05)
    print("WARN: mode not confirmed within timeout")
    return False
# def

def send_long_command(master, cmd, confirmation, p1, p2, p7):
    master.mav.command_long_send(
        master.target_system, master.target_component,
        cmd, confirmation, p1, p2, 0, 0, 0, 0, p7
    )
# def

ALTCTL       = 2
POSCTL       = 3
AUTO         = 4  # PX4_CUSTOM_MAIN_MODE_AUTO
AUTO_MISSION = 4  # PX4_CUSTOM_SUB_MODE_AUTO_MISSION
STABILIZED   = 7

def set_mode(master, mode, sub_mode, timeout=5.0):
    # Include MANUAL_INPUT so virtual sticks are accepted immediately
    base_mode   = (mavutil.mavlink.MAV_MODE_FLAG_CUSTOM_MODE_ENABLED |
                   mavutil.mavlink.MAV_MODE_FLAG_MANUAL_INPUT_ENABLED)
    custom_main = mode  # ALTCTL main mode in your mapping
    custom_sub = sub_mode

    send_long_command(master,
                      mavutil.mavlink.MAV_CMD_DO_SET_MODE,
                      0,
                      base_mode,     # param1
                      custom_main,   # param2 (PX4 main mode)
                      custom_sub)             # param7 unused

    print("Requested [%d/%d] via MAV_CMD_DO_SET_MODE" % (mode,sub_mode))
    return wait_for_px4_mode(master, want_main=custom_main, want_sub=0, timeout=timeout)
# def

def set_fw_mode(master, timeout=5.0):
    """
    Command a PX4 VTOL (e.g. tailsitter) to transition to Fixed-Wing mode.
    """
    master.mav.command_long_send(
        master.target_system,master.target_component,
        mavutil.mavlink.MAV_CMD_DO_VTOL_TRANSITION,
        0,          # confirmation
        4, 0, 0, 0, 0, 0, 0   # param1=4 -> FW transition
    )
    print("Requested transition to Fixed-Wing mode")

    # Optional: wait until transition is complete
    t_end = time.time() + timeout
    while time.time() < t_end:
        msg = master.recv_match(type='VTOL_TRANSITION_INFO', blocking=False)
        if msg:
            # possible states: MC=1, FW=2, TRANSITION_TO_MC=3, TRANSITION_TO_FW=4
            if msg.state == 2:
                print("Transition complete: now in Fixed-Wing mode.")
                return True
        time.sleep(0.1)
    print("WARN: FW transition not confirmed within timeout")
    return False
# def

def ThrottlePitchYawRollSecs(pumper, throt_0_1000, pitch_m1000_p1000, roll_m1000_p1000, yaw_m1000_p1000, secs):
    """
    Hold throttle, yaw, and roll for a duration.
      z (throttle): 0..1000
      r (yaw):     -1000..1000
      x (roll):    -1000..1000  (negative = left bank, positive = right bank)
    """
    # set desired sticks
    pumper.set_sticks(z=throt_0_1000, r=yaw_m1000_p1000, x=pitch_m1000_p1000, y=roll_m1000_p1000)
    print(f"Throttle[{throt_0_1000}] Pitch[{pitch_m1000_p1000}] Roll[{roll_m1000_p1000}] Yaw[{yaw_m1000_p1000}] Duration[{secs}]")

    t_end = time.time() + secs
    while time.time() < t_end:
        print(".", end="", flush=True)
        time.sleep(0.1)

    # neutralize roll and yaw after the period
    pumper.set_sticks(r=0, x=0)
    print("")
# def

def Arm(master):
    master.mav.command_long_send(
        master.target_system, master.target_component,
        mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM,
        0, 1, 0, 0, 0, 0, 0, 0
    )
    ack = wait_for_command_ack(master, mavutil.mavlink.MAV_CMD_COMPONENT_ARM_DISARM, timeout=5)
    print("ARM ACK:", ack if ack is not None else "none")

    if not wait_until_armed(master, timeout=10):
        raise TimeoutError("Vehicle did not arm within timeout")
    print("Armed")
# def

# -------------------- Main --------------------

# Connect (Windows listening on port from PX4 SITL)
master = mavutil.mavlink_connection('udpin:0.0.0.0:14560', source_system=255)
print("Connected...")
master.mav.ping_send(int(time.time()*1e6), 0, 0, 0)
hb = master.wait_heartbeat(timeout=10)
print("Heartbeat received")

# Select ALTCTL via SET_MODE (with MANUAL_INPUT flag)
set_mode(master,ALTCTL,0)
# set_mode(master,POSCTL,0)
# set_mode(master,AUTO,AUTO_MISSION)

# Start background MANUAL_CONTROL pumper
pumper = ManualControlPumper(master, freq_hz=20.0)
print("Manual control pumper started.")

# Arm
Arm(master)

try:
    # Pilot sim                      throt pit roll  yaw  secs
    ThrottlePitchYawRollSecs(pumper,  900,  0,   0,    0, 20.0)   # climb
    ThrottlePitchYawRollSecs(pumper,  500,  0,   0,    0,  2.0)   # hover
    ThrottlePitchYawRollSecs(pumper,  500,  0,   0,  900,  4.0)   # hover/turn
    ThrottlePitchYawRollSecs(pumper,  500,  0,   0,    0,  4.0)   # hover
    set_fw_mode(master)
    ThrottlePitchYawRollSecs(pumper,  500,  0,   0,    0, 10.0)   # cruise straight
    #set_mode(master,STABILIZED,0)
    #ThrottlePitchYawRollSecs(pumper,   50,  0,   0,    0, 30.0)   # dive

    ThrottlePitchYawRollSecs(pumper,  500,  0, 500,    0, 20.0)   # cruise turn
    ThrottlePitchYawRollSecs(pumper,  500,  0,   0,    0, 10.0)   # cruise straight
    ThrottlePitchYawRollSecs(pumper,  500,  0, 700,    0, 20.0)   # cruise turn
    ThrottlePitchYawRollSecs(pumper,  500,  0,   0,    0, 20.0)   # cruise straight
finally:
    # throttle to low, neutralize yaw, stop pumper
    pumper.set_sticks(z=0, r=0)
    time.sleep(0.5)
    pumper.stop()
