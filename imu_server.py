"""
RealSense IMU demo server.
Streams live accel, gyro, and computed orientation over WebSocket;
serves the demo UI over HTTP.
"""
import asyncio
import json
import math
import sys
import threading
import time
from pathlib import Path

import pyrealsense2 as rs

# Optional: aiohttp for HTTP server
try:
    from aiohttp import web
    from aiohttp import WSMsgType
    HAS_AIOHTTP = True
except ImportError:
    HAS_AIOHTTP = False

try:
    import websockets
    HAS_WS = True
except ImportError:
    HAS_WS = False


# --- Complementary filter for orientation (roll, pitch, yaw) ---
# Fuses gyro (integrated) with accelerometer (tilt from gravity).
# Alpha: blend; higher = trust accel more for tilt.
ALPHA = 0.98
DT_MIN = 0.001
DT_MAX = 0.5


class OrientationFilter:
    def __init__(self):
        self.roll, self.pitch, self.yaw = 0.0, 0.0, 0.0
        self._last_ts = None

    def update(self, accel_xyz, gyro_xyz, ts_ns):
        t = ts_ns * 1e-9
        if self._last_ts is None:
            self._last_ts = t
            return self.roll, self.pitch, self.yaw
        dt = t - self._last_ts
        self._last_ts = t
        dt = max(DT_MIN, min(DT_MAX, dt))

        ax, ay, az = accel_xyz
        gx, gy, gz = gyro_xyz

        # Gyro integration (rad/s -> rad)
        self.roll += gx * dt
        self.pitch += gy * dt
        self.yaw += gz * dt

        # Tilt from accelerometer (gravity direction)
        norm = math.sqrt(ax * ax + ay * ay + az * az) or 1e-9
        ax, ay, az = ax / norm, ay / norm, az / norm
        acc_roll = math.atan2(ay, math.sqrt(ax * ax + az * az))
        acc_pitch = math.atan2(-ax, math.sqrt(ay * ay + az * az))

        # Complementary filter: blend gyro-integrated with accel tilt
        self.roll = ALPHA * self.roll + (1 - ALPHA) * acc_roll
        self.pitch = ALPHA * self.pitch + (1 - ALPHA) * acc_pitch
        # Yaw has no accel correction (no magnetometer)

        return self.roll, self.pitch, self.yaw


def _process_motion_frame(f, state: dict, filt: OrientationFilter):
    """Update state from one motion frame; update orientation when we have both accel and gyro."""
    if not f.is_motion_frame():
        return
    mf = f.as_motion_frame()
    md = mf.get_motion_data()
    ts = mf.get_timestamp()
    st = mf.get_profile().stream_type()
    if st == rs.stream.accel:
        state["accel"] = [md.x, md.y, md.z]
        state["accel_ts"] = ts
    elif st == rs.stream.gyro:
        state["gyro"] = [md.x, md.y, md.z]
        state["gyro_ts"] = ts
    if state.get("accel") is not None and state.get("gyro") is not None:
        ts = state.get("gyro_ts", state.get("accel_ts", 0))
        roll, pitch, yaw = filt.update(state["accel"], state["gyro"], ts)
        state["orientation"] = {
            "roll": math.degrees(roll),
            "pitch": math.degrees(pitch),
            "yaw": math.degrees(yaw),
        }


def _device_has_motion(ctx):
    """Return (has_motion, device_name_or_none)."""
    try:
        devs = ctx.query_devices()
        n = devs.size() if hasattr(devs, "size") else len(devs)
        if n == 0:
            return False, None
        dev = devs[0] if hasattr(devs, "__getitem__") else devs.get_device(0)
        try:
            name = dev.get_info(rs.camera_info.name)
        except Exception:
            name = "RealSense"
        for sensor in dev.query_sensors():
            if getattr(sensor, "is_motion_sensor", lambda: False)():
                return True, name
            for p in sensor.get_stream_profiles():
                try:
                    if p.stream_type() in (rs.stream.accel, rs.stream.gyro):
                        return True, name
                except Exception:
                    pass
        return False, name
    except Exception:
        return False, None


def _wait_for_device(ctx, max_tries=5, delay_sec=1.5):
    """Retry device enumeration (USB can be slow to appear). Returns (has_motion, dev_name)."""
    for attempt in range(max_tries):
        has_motion, dev_name = _device_has_motion(ctx)
        if dev_name is not None:
            return has_motion, dev_name
        if attempt < max_tries - 1:
            print(f"[IMU] No device yet (attempt {attempt + 1}/{max_tries}), waiting {delay_sec}s...", file=sys.stderr)
            time.sleep(delay_sec)
    return False, None


def run_realsense_imu(state: dict, stop_event: threading.Event):
    """Run RealSense IMU in a background thread; update shared state."""
    def set_error(msg: str):
        state["error"] = msg
        state["running"] = False
        print(msg, file=sys.stderr)

    state["error"] = "Connecting to camera..."
    print("[IMU] Starting...", file=sys.stderr)
    try:
        ctx = rs.context()
        has_motion, dev_name = _wait_for_device(ctx)
        print(f"[IMU] Device: {dev_name}, has_motion: {has_motion}", file=sys.stderr)
        if not has_motion:
            if dev_name:
                set_error(
                    f"Camera '{dev_name}' does not support IMU (accel/gyro). "
                    "Use a model with built-in IMU: D435i, D455, or T265."
                )
            else:
                set_error("No RealSense camera connected, or camera has no IMU. Use D435i or D455.")
            return

        # Use sensor API directly (bypasses pipeline "Couldn't resolve requests" on some setups)
        devs = ctx.query_devices()
        dev = devs[0] if hasattr(devs, "__getitem__") else devs.get_device(0)
        motion_sensor = None
        for s in dev.query_sensors():
            if getattr(s, "is_motion_sensor", lambda: False)():
                motion_sensor = s
                break
        if motion_sensor is None:
            set_error("Device has no motion sensor.")
            return

        accel_profile = None
        gyro_profile = None
        for p in motion_sensor.get_stream_profiles():
            try:
                st = p.stream_type()
                if st == rs.stream.accel and accel_profile is None:
                    accel_profile = p
                elif st == rs.stream.gyro and gyro_profile is None:
                    gyro_profile = p
                if accel_profile and gyro_profile:
                    break
            except Exception:
                pass
        if not accel_profile or not gyro_profile:
            set_error("Motion sensor has no accel or gyro profile.")
            return

        filt = OrientationFilter()
        queue = rs.frame_queue(100)

        print("[IMU] Opening motion sensor with device profiles...", file=sys.stderr)
        try:
            motion_sensor.open([accel_profile, gyro_profile])
            motion_sensor.start(queue)
        except Exception as e2:
            set_error(str(e2))
            return

        print("[IMU] Motion sensor started, reading frames...", file=sys.stderr)
        state["error"] = None
        state["running"] = True
        try:
            while not stop_event.is_set():
                try:
                    frame = queue.wait_for_frame(timeout_ms=500)
                    if frame:
                        _process_motion_frame(frame, state, filt)
                except RuntimeError:
                    continue
        finally:
            try:
                motion_sensor.stop()
                motion_sensor.close()
            except Exception:
                pass
            state["running"] = False
    except BaseException as e:
        set_error(str(e))
    finally:
        if not state.get("running") and (state.get("error") in (None, "Connecting to camera...")):
            set_error("IMU could not start. Connect a D435i or D455 and restart the server.")


async def ws_broadcast(websocket, state: dict):
    """Send IMU state to client at ~60 Hz."""
    try:
        while True:
            # Use defaults when value is missing or None so we never send null
            accel = state.get("accel")
            gyro = state.get("gyro")
            orient = state.get("orientation")
            running = state.get("running", False)
            err = state.get("error")
            if not running and not err:
                err = "IMU not running. Check terminal where you started the server for the error."
            snap = {
                "accel": accel if accel is not None else [0.0, 0.0, 0.0],
                "gyro": gyro if gyro is not None else [0.0, 0.0, 0.0],
                "orientation": orient if orient is not None else {"roll": 0.0, "pitch": 0.0, "yaw": 0.0},
                "running": running,
                "error": err,
            }
            await websocket.send(json.dumps(snap))
            await asyncio.sleep(1 / 60)
    except Exception:
        pass


def main():
    # Check from main thread whether any RealSense is visible (diagnostic)
    try:
        ctx = rs.context()
        devs = ctx.query_devices()
        n = devs.size() if hasattr(devs, "size") else len(devs)
        print(f"[Startup] RealSense devices visible from main thread: {n}", file=sys.stderr)
        if n == 0:
            print("[Startup] Tip: Plug in D435i to a USB 3 port; close RealSense Viewer if open.", file=sys.stderr)
    except Exception as e:
        print(f"[Startup] Could not enumerate devices: {e}", file=sys.stderr)

    state = {"running": False, "accel": None, "gyro": None, "orientation": None}
    stop_event = threading.Event()
    thread = threading.Thread(target=run_realsense_imu, args=(state, stop_event))
    thread.daemon = True
    thread.start()

    static_dir = Path(__file__).resolve().parent / "static"
    if not static_dir.is_dir():
        static_dir.mkdir(parents=True)

    if HAS_AIOHTTP and HAS_WS:
        async def start_servers():
            app = web.Application()

            async def serve_js(request):
                name = request.match_info.get("name", "")
                if not name or ".." in name:
                    raise web.HTTPNotFound()
                path = static_dir / "js" / name
                if not path.is_file():
                    raise web.HTTPNotFound()
                return web.FileResponse(path)

            app.router.add_get("/js/{name}", serve_js)
            app.router.add_static("/", static_dir, name="static", show_index=True)
            runner = web.AppRunner(app)
            await runner.setup()
            site = web.TCPSite(runner, "127.0.0.1", 8080)
            await site.start()
            print("HTTP server: http://127.0.0.1:8080")
            async with websockets.serve(
                lambda ws: ws_broadcast(ws, state),
                "127.0.0.1", 8765
            ):
                print("WebSocket server: ws://127.0.0.1:8765")
                await asyncio.Future()

        def quiet_connection_reset(loop, ctx):
            exc = ctx.get("exception")
            if isinstance(exc, ConnectionResetError):
                return  # client disconnected; ignore
            loop.default_exception_handler(ctx)

        try:
            loop = asyncio.new_event_loop()
            loop.set_exception_handler(quiet_connection_reset)
            loop.run_until_complete(start_servers())
        except KeyboardInterrupt:
            pass
    else:
        # Fallback: only WebSocket server; user opens static/index.html manually
        async def run_ws_only():
            async with websockets.serve(
                lambda ws: ws_broadcast(ws, state),
                "127.0.0.1", 8765
            ):
                print("WebSocket: ws://127.0.0.1:8765")
                print("Open static/index.html in a browser (file:// or any HTTP server).")
                await asyncio.Future()

        def quiet_connection_reset(loop, ctx):
            exc = ctx.get("exception")
            if isinstance(exc, ConnectionResetError):
                return
            loop.default_exception_handler(ctx)

        try:
            loop = asyncio.new_event_loop()
            loop.set_exception_handler(quiet_connection_reset)
            loop.run_until_complete(run_ws_only())
        except KeyboardInterrupt:
            pass

    stop_event.set()
    thread.join(timeout=2)


if __name__ == "__main__":
    main()
