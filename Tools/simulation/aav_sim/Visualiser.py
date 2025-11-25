#!/usr/bin/env python3
# Visualise STL with MAVLink ATTITUDE_QUATERNION (UDP in 0.0.0.0:14570)
# Model path is hard-coded to .\Manta-BP-V2_FRD.stl
# Quaternion-only; optional pitch offset BEFORE rendering (no axis transposition).
# No keyboard controls; solid surface rendering; overlay throttled to ~10 Hz.
# Camera set so X is horizontal and Z points down on screen.

import os
import time
import math
import numpy as np
import pyvista as pv
from pymavlink import mavutil

try:
    import vtk
except Exception:
    raise RuntimeError("VTK is required (install pyvista which includes VTK)")

# ----- CONFIG -----
MODEL_PATH       = r".\Manta-BP-V2_FRD.stl"
LISTEN_ADDR      = "udpin:0.0.0.0:14570"
INTERVAL_MS      = 16      # render/attitude tick (~60 Hz)
OVERLAY_HZ       = 1.0    # text overlay update rate
SMOOTH_SHADING   = False   # set True for smooth shading
PITCH_OFFSET_DEG = 0.0     # pitch offset applied before rendering
# ------------------

def euler_to_matrix(roll, pitch, yaw):
    # ZYX convention: R = Rz(yaw) * Ry(pitch) * Rx(roll)
    sr, cr = math.sin(roll), math.cos(roll)
    sp, cp = math.sin(pitch), math.cos(pitch)
    sy, cy = math.sin(yaw), math.cos(yaw)
    Rz = np.array([[cy, -sy, 0],
                   [sy,  cy, 0],
                   [ 0,   0, 1]], dtype=float)
    Ry = np.array([[ cp, 0, sp],
                   [  0, 1,  0],
                   [-sp, 0, cp]], dtype=float)
    Rx = np.array([[1,  0,   0],
                   [0, cr, -sr],
                   [0, sr,  cr]], dtype=float)
    R = Rz @ Ry @ Rx
    M = np.eye(4, dtype=float)
    M[:3, :3] = R
    return M

def quat_to_matrix(w, x, y, z):
    n = math.sqrt(w*w + x*x + y*y + z*z)
    if n == 0:
        return np.eye(3, dtype=float)
    w, x, y, z = w/n, x/n, y/n, z/n
    xx, yy, zz = x*x, y*y, z*z
    xy, xz, yz = x*y, x*z, y*z
    wx, wy, wz = w*x, w*y, w*z
    return np.array([
        [1-2*(yy+zz), 2*(xy-wz),   2*(xz+wy)],
        [2*(xy+wz),   1-2*(xx+zz), 2*(yz-wx)],
        [2*(xz-wy),   2*(yz+wx),   1-2*(xx+yy)]
    ], dtype=float)

def quat_to_euler_zyx(w, x, y, z):
    # Returns roll (X), pitch (Y), yaw (Z) in radians, ZYX convention
    n = math.sqrt(w*w + x*x + y*y + z*z)
    if n == 0:
        return 0.0, 0.0, 0.0
    w, x, y, z = w/n, x/n, y/n, z/n
    r00 = 1 - 2*(y*y + z*z)
    r10 = 2*(x*y + z*w)
    r20 = 2*(x*z - y*w)
    r21 = 2*(y*z + x*w)
    r22 = 1 - 2*(x*x + y*y)
    pitch = -math.asin(max(-1.0, min(1.0, r20)))
    if abs(r20) < 0.999999:
        roll = math.atan2(r21, r22)
        yaw  = math.atan2(r10, r00)
    else:
        roll = math.atan2(-2*(y*z - x*w), 1 - 2*(x*x + z*z))
        yaw  = 0.0
    return roll, pitch, yaw

def numpy_to_vtk_matrix4x4(M):
    mat = vtk.vtkMatrix4x4()
    for r in range(4):
        for c in range(4):
            mat.SetElement(r, c, float(M[r, c]))
    return mat

def attach_observer(iren, event_name, cb):
    if hasattr(iren, "add_observer"):
        return iren.add_observer(event_name, cb)
    if hasattr(iren, "AddObserver"):
        return iren.AddObserver(event_name, cb)
    raise AttributeError("Interactor has no add_observer/AddObserver")

def start_repeating_timer(iren, interval_ms):
    if hasattr(iren, "create_timer"):
        return iren.create_timer(interval_ms)
    if hasattr(iren, "create_repeating_timer"):
        return iren.create_repeating_timer(interval_ms)
    if hasattr(iren, "CreateRepeatingTimer"):
        return iren.CreateRepeatingTimer(interval_ms)
    if hasattr(iren, "create_one_shot_timer"):
        return iren.create_one_shot_timer(interval_ms)
    if hasattr(iren, "CreateOneShotTimer"):
        return iren.CreateOneShotTimer(interval_ms)
    raise AttributeError("No timer creation method on interactor")

def main():
    if not os.path.exists(MODEL_PATH):
        raise SystemExit("Model not found: %s" % MODEL_PATH)

    # Load and prep mesh
    mesh = pv.read(MODEL_PATH)
    mesh = mesh.triangulate().compute_normals(auto_orient_normals=True, inplace=False)
    center = np.array(mesh.center, dtype=float)

    # Viewer
    p = pv.Plotter(window_size=(1100, 800))
    actor = p.add_mesh(mesh, smooth_shading=bool(SMOOTH_SHADING), specular=0.2)
    # Solid surface rendering
    prop = actor.GetProperty()
    if hasattr(prop, "SetRepresentation"):
        prop.SetRepresentation(2)  # surface
    if hasattr(prop, "EdgeVisibilityOff"):
        prop.EdgeVisibilityOff()

    p.show_axes()
    p.set_background("white")

    # --- Camera: X horizontal, Z down (look from +Y toward origin) ---
    dist = float(max(mesh.length, 1.0) * 1.5)
    cam = getattr(p, "camera", None) or p.renderer.GetActiveCamera()
    cam.SetPosition(-dist, 0.0, 0.0)     # eye at +Y
    cam.SetFocalPoint(0.0, 0.0, 0.0)    # look at origin
    cam.SetViewUp(0.0, 0.0, -1.0)       # screen "up" is -Z -> Z points down on screen
    try:
        cam.SetParallelProjection(True) # orthographic is often nicer for HUD-like views
    except Exception:
        pass
    p.reset_camera_clipping_range()
    # DO NOT call p.camera_position = "iso" anywhere; it will override the above.

    # Text overlay actor (updated at ~10 Hz)
    text_actor = p.add_text("Pitch: waiting  Roll: waiting  Yaw: waiting")

    # MAVLink connection
    mav = mavutil.mavlink_connection(LISTEN_ADDR, source_system=255)
    print("Connected...")
    try:
        mav.mav.ping_send(int(time.time()*1e6), 0, 0, 0)
        hb = mav.wait_heartbeat(timeout=10)
        print("Heartbeat received")
    except Exception:
        print("No heartbeat within timeout; continuing to listen for ATTITUDE_QUATERNION...")

    # Request rate (may be ignored by PX4)
    try:
        mav.mav.request_data_stream_send(
            mav.target_system or 1,
            mav.target_component or 1,
            mavutil.mavlink.MAV_DATA_STREAM_EXTRA1,
            50,
            1
        )
    except Exception:
        pass

    state = {
        "have_quat": False,
        "quat": (1.0, 0.0, 0.0, 0.0),  # w, x, y, z
        "one_shot": False,
        "interval": int(INTERVAL_MS),
        "timer_started": False,
        "last_overlay_t": 0.0,
        "overlay_period": 1.0 / float(OVERLAY_HZ),
    }

    def poll_mav_quat_only():
        # Only accept ATTITUDE_QUATERNION to avoid tailsitter frame flips
        for _ in range(10):
            msg = mav.recv_match(type=["ATTITUDE_QUATERNION"], blocking=False)
            if msg is None:
                break
            if msg.get_type() == "ATTITUDE_QUATERNION":
                w = float(msg.q1); x = float(msg.q2); y = float(msg.q3); z = float(msg.q4)
                state["quat"] = (w, x, y, z)
                state["have_quat"] = True

    def apply_attitude_from_quat_with_pitch_offset():
        if not state["have_quat"]:
            return
        # Convert quaternion -> ZYX Euler, apply pitch offset if any, rebuild transform
        roll, pitch, yaw = quat_to_euler_zyx(*state["quat"])
        pitch += math.radians(PITCH_OFFSET_DEG)

        M4 = euler_to_matrix(roll, pitch, yaw)
        T1 = np.eye(4); T1[:3, 3] = -center
        T2 = np.eye(4); T2[:3, 3] =  center
        X = T2 @ M4 @ T1

        xf = vtk.vtkTransform()
        xf.PostMultiply()
        xf.SetMatrix(numpy_to_vtk_matrix4x4(X))
        actor.SetUserTransform(xf)

    def update_overlay_throttled():
        nonlocal text_actor
        now = time.time()
        if (now - state["last_overlay_t"]) < state["overlay_period"]:
            return

        state["last_overlay_t"] = now
        r, p_, y = quat_to_euler_zyx(*state["quat"])
        p_deg = math.degrees(p_)
        r_deg = math.degrees(r)
        y_deg = math.degrees(y)
        s = ("Pitch: %.1f deg  Roll: %.1f deg  Yaw: %.1f deg") % (p_deg, r_deg, y_deg)

        # Prefer SetInput (VTK 9+)
        try:
            if hasattr(text_actor, "SetInput"):
                text_actor.SetInput(s)
                return
        except Exception:
            pass
        # Try mapper.SetInput on older variants
        try:
            get_mapper = getattr(text_actor, "GetMapper", None)
            if callable(get_mapper):
                mapper = get_mapper()
                if hasattr(mapper, "SetInput"):
                    mapper.SetInput(s)
                    return
        except Exception:
            pass
        # Fallback: recreate the text actor (still throttled)
        try:
            p.remove_actor(text_actor)
        except Exception:
            pass
        text_actor = p.add_text(s, font_size=10)

    def vtk_tick(obj, ev):
        poll_mav_quat_only()
        apply_attitude_from_quat_with_pitch_offset()
        update_overlay_throttled()
        p.render()
        if state["one_shot"]:
            try:
                start_repeating_timer(p.iren, state["interval"])
            except Exception:
                pass

    def start_timer_once(*_):
        if state["timer_started"]:
            return
        state["timer_started"] = True
        repeating_names = ("create_timer", "create_repeating_timer", "CreateRepeatingTimer")
        state["one_shot"] = not any(hasattr(p.iren, n) for n in repeating_names)
        attach_observer(p.iren, "TimerEvent", vtk_tick)
        start_repeating_timer(p.iren, state["interval"])

    if hasattr(p, "add_on_render_callback"):
        p.add_on_render_callback(start_timer_once)
    else:
        start_timer_once()

    p.show()

if __name__ == "__main__":
    main()
