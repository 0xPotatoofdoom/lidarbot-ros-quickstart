#!/usr/bin/env python3
"""The rover's control page for the iPad (modelled on Howard's): serves page.html on the Tailscale
address only, so only the owner's own devices reach it.

  /      the page: live status, the rover's camera (FPV) or the live map, touch or gamepad driving,
         mode buttons and STOP
  /ws    status out every 0.2 s; driving, camera aiming, modes and STOP in. One device drives at a
         time; anyone can press STOP. Drive commands that arrive late (stuck in the network, then
         a burst) are dropped, and the firmware stops the wheels 0.5 s after they stop coming.
  /cam   the rover's camera, one frame at a time: the next is sent only after the page has shown
         the last, so the picture never falls behind. The camera stream runs only while watched.
  /map.png  the live map with the rover, the route home and home.

Modes go through the mode manager (/rover_cmd), so the page, the gamepad menu and the display
always agree on what is running. Driving from the page stops any autonomous mode first.
"""
from __future__ import annotations

import asyncio
import io
import json
import math
import os
import shutil
import subprocess
import threading
import time
from pathlib import Path

import yaml
from aiohttp import ClientSession, ClientTimeout, WSMsgType, web
from PIL import Image, ImageDraw

import rclpy
from geometry_msgs.msg import Twist, Vector3
from nav_msgs.msg import OccupancyGrid, Odometry
from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy, qos_profile_sensor_data
from sensor_msgs.msg import LaserScan
from std_msgs.msg import Float32, String, UInt8
from tf2_ros import Buffer, TransformListener

HERE = Path(__file__).resolve().parent
PORT = 8080
CAM_STREAM = os.environ.get("ROVER_CAM", "http://192.168.1.227:81/stream")
ROUTE = Path.home() / "lidarbot/config/home_route.yaml"
STALE = 0.35            # s a drive command may lag behind the best seen before it's dropped
V_MAX, W_MAX = 0.35, 2.0
GUARD, HALF = 0.20, 0.14
PTZ_RATE = 90.0         # deg/s with the look pad fully over
PAN, TILT = (-90.0, 90.0), (-90.0, 15.0)


class Ros:
    """Everything the page shows or commands, on its own thread."""

    def __init__(self) -> None:
        rclpy.init()
        n = self.node = rclpy.create_node("rover_web")
        self.s = dict(volts=None, guard=None, guard_t=0.0, mode=None, mode_t=0.0, menu={}, v=0.0, w=0.0)
        self.scan: LaserScan | None = None
        self.map: OccupancyGrid | None = None
        self.ptz = [0.0, -42.0]
        self.tf = Buffer()
        TransformListener(self.tf, n)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL, reliability=ReliabilityPolicy.RELIABLE)
        n.create_subscription(Float32, "/battery", lambda m: self.s.update(volts=m.data), qos_profile_sensor_data)
        n.create_subscription(UInt8, "/battery_guard", lambda m: self.s.update(guard=m.data, guard_t=time.monotonic()),
                              qos_profile_sensor_data)
        n.create_subscription(String, "/rover_mode", lambda m: self.s.update(mode=m.data, mode_t=time.monotonic()), 10)
        n.create_subscription(String, "/rover_menu", self._menu, 10)
        n.create_subscription(Odometry, "/odom", self._odom, 10)
        n.create_subscription(LaserScan, "/scan", lambda m: setattr(self, "scan", m), qos_profile_sensor_data)
        n.create_subscription(OccupancyGrid, "/map", lambda m: setattr(self, "map", m), latched)
        n.create_subscription(Vector3, "/ptz_angle", lambda m: setattr(self, "ptz_seen", [m.x, m.y]), qos_profile_sensor_data)
        self.cmd = n.create_publisher(Twist, "/cmd_vel", 10)
        self.ptz_pub = n.create_publisher(Vector3, "/cmd_ptz_angle", qos_profile_sensor_data)
        self.mode_cmd = n.create_publisher(String, "/rover_cmd", 10)
        threading.Thread(target=rclpy.spin, args=(n,), daemon=True).start()

    def _menu(self, m: String) -> None:
        try:
            self.s["menu"] = json.loads(m.data)
        except ValueError:
            pass

    def _odom(self, m: Odometry) -> None:
        self.s["v"], self.s["w"] = m.twist.twist.linear.x, m.twist.twist.angular.z

    def pose(self) -> tuple[float, float, float] | None:
        try:
            t = self.tf.lookup_transform("map", "base_footprint", rclpy.time.Time())
        except Exception:
            return None
        q = t.transform.rotation
        return (t.transform.translation.x, t.transform.translation.y,
                math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z)))

    def clear(self, back: bool) -> float:
        s = self.scan
        if s is None:
            return 0.0
        best = math.inf
        for i, r in enumerate(s.ranges):
            if s.range_min < r < s.range_max:
                a = s.angle_min + i * s.angle_increment
                x, y = r * math.cos(a) - 0.028, r * math.sin(a)
                along = -x if back else x
                if along > 0 and abs(y) < HALF:
                    best = min(best, along)
        return best

    def drive(self, v: float, w: float) -> None:
        v = max(-1.0, min(1.0, v)) * V_MAX
        w = max(-1.0, min(1.0, w)) * W_MAX
        if v > 0 and self.clear(False) < GUARD or v < 0 and self.clear(True) < GUARD:
            v = 0.0
        t = Twist()
        t.linear.x, t.angular.z = v, w
        self.cmd.publish(t)

    def look(self, pan_rate: float, tilt_rate: float, dt: float) -> None:
        if not pan_rate and not tilt_rate:
            return
        base = getattr(self, "ptz_seen", self.ptz)
        if not hasattr(self, "ptz_moving"):
            self.ptz = list(base)
        self.ptz_moving = True
        self.ptz[0] = max(PAN[0], min(PAN[1], self.ptz[0] - pan_rate * PTZ_RATE * dt))
        self.ptz[1] = max(TILT[0], min(TILT[1], self.ptz[1] - tilt_rate * PTZ_RATE * dt))
        self.ptz_pub.publish(Vector3(x=self.ptz[0], y=self.ptz[1], z=0.0))

    def stop(self) -> None:
        self.cmd.publish(Twist())
        self.mode_cmd.publish(String(data="stop"))


ros: Ros
clients: dict = {}
state = dict(driver=None)


def pi_stats() -> dict:
    try:
        c = int(Path("/sys/class/thermal/thermal_zone0/temp").read_text()) / 1000
    except (OSError, ValueError):
        c = None
    return {"cpu_c": round(c) if c else None, "disk_mb": shutil.disk_usage("/").free // 2 ** 20,
            "load": round(os.getloadavg()[0], 1)}


def status(ws) -> dict:
    s, now = ros.s, time.monotonic()
    up = now - s["guard_t"] < 3
    menu = s["menu"] or {}
    mode = s["mode"] if now - s["mode_t"] < 3 else None
    p = ros.pose()
    return dict(up=up, volts=s["volts"], guard=s["guard"] if up else None,
                mode=mode or ("MANUAL" if state["driver"] else None), running=menu.get("running"),
                note=menu.get("note", ""), items=menu.get("items", []),
                pose=[round(p[0], 2), round(p[1], 2), round(math.degrees(p[2]))] if p else None,
                v=round(s["v"], 2), w=round(s["w"], 2), front=round(min(ros.clear(False), 9.9), 2),
                you=state["driver"] is ws, taken=state["driver"] is not None, **pi_stats())


def release(ws) -> None:
    if state["driver"] is ws:
        state["driver"] = None
        ros.drive(0, 0)


def same_origin(req) -> bool:
    return req.headers.get("Origin", "").split("//")[-1] == req.host


async def socket_(req):
    if not same_origin(req):
        raise web.HTTPForbidden()                       # other websites can't drive it
    ws = web.WebSocketResponse(heartbeat=5)
    await ws.prepare(req)
    clients[ws] = None
    last = time.monotonic()
    try:
        async for m in ws:
            if m.type != WSMsgType.TEXT:
                continue
            try:
                d = json.loads(m.data)
            except ValueError:
                continue
            if not isinstance(d, dict):
                continue
            if d.get("stop"):
                ros.stop()
                continue
            if "ping" in d:
                await ws.send_json({"pong": d["ping"]})
                continue
            if d.get("run") in ("EXPLORE", "PATROL", "GO HOME", "TEACH HOME"):
                release(ws)
                ros.mode_cmd.publish(String(data=f"run {d['run']}"))
                continue
            if d.get("take") and state["driver"] in (None, ws):
                if state["driver"] is None:
                    ros.mode_cmd.publish(String(data="stop"))   # an autonomous mode gives way
                state["driver"] = ws
            if d.get("release"):
                release(ws)
            if state["driver"] is not ws or "t" not in d:
                continue
            lag = time.monotonic() - float(d["t"]) / 1000
            best = clients[ws]
            clients[ws] = best = lag if best is None else min(best + 0.0002, lag)
            if lag - best > STALE:
                continue
            now = time.monotonic()
            dt, last = min(now - last, 0.2), now
            dv = d.get("drive") or [0, 0]
            ros.drive(float(dv[0]), float(dv[1]))
            lk = d.get("look") or [0, 0]
            ros.look(float(lk[0]), float(lk[1]), dt)
    finally:
        clients.pop(ws, None)
        release(ws)
    return ws


class Camera:
    """Reads the rover camera's MJPEG stream while someone watches; keeps the newest frame."""

    def __init__(self) -> None:
        self.viewers = 0
        self.task = None
        self.frame = None
        self.n = 0
        self.new = asyncio.Condition()

    async def run(self) -> None:
        idle = time.monotonic()
        try:
            async with ClientSession(timeout=ClientTimeout(sock_read=8)) as http:
                while True:
                    async with http.get(CAM_STREAM) as r:
                        buf = b""
                        async for chunk in r.content.iter_chunked(32768):
                            buf += chunk
                            z = buf.rfind(b"\xff\xd9")
                            if z < 0:
                                continue
                            a = buf.rfind(b"\xff\xd8", 0, z)
                            if a >= 0:
                                async with self.new:
                                    self.frame, self.n = buf[a:z + 2], self.n + 1
                                    self.new.notify_all()
                            buf = buf[z + 2:]
                            t = time.monotonic()
                            idle = t if self.viewers else idle
                            if t - idle > 2:
                                return
                    await asyncio.sleep(2)
        except Exception as e:                              # camera off or out of Wi-Fi: try again later
            print("camera:", e, flush=True)
        finally:
            self.task = None
            if self.viewers:
                await asyncio.sleep(2)
                self.start()

    def start(self) -> None:
        if not self.task:
            self.task = asyncio.create_task(self.run())


async def cam(req):
    if not same_origin(req):
        raise web.HTTPForbidden()
    ws = web.WebSocketResponse(heartbeat=5)
    await ws.prepare(req)
    c = req.app["cam"]
    seen = c.n
    c.viewers += 1
    c.start()
    try:
        while not ws.closed:
            async with c.new:
                await asyncio.wait_for(c.new.wait_for(lambda: c.n != seen), 10)
                seen, f = c.n, c.frame
            await ws.send_bytes(f)
            if (await ws.receive(timeout=5)).type != WSMsgType.TEXT:
                break
    except (asyncio.TimeoutError, ConnectionError):
        pass
    finally:
        c.viewers -= 1
    return ws


_map_cache = {"t": 0.0, "png": b""}


def render_map() -> bytes:
    m = ros.map
    if m is None:
        img = Image.new("RGB", (400, 300), (20, 23, 26))
        ImageDraw.Draw(img).text((20, 140), "no map yet (slam not running?)", fill=(154, 165, 174))
    else:
        i = m.info
        g = [(205 if v < 0 else 255 if v < 20 else 30) for v in m.data]
        img = Image.frombytes("L", (i.width, i.height), bytes(g)).transpose(Image.FLIP_TOP_BOTTOM).convert("RGB")
        S = 3
        img = img.resize((i.width * S, i.height * S), Image.NEAREST)
        d = ImageDraw.Draw(img)
        px = lambda x, y: ((x - i.origin.position.x) / i.resolution * S,
                           (i.height - (y - i.origin.position.y) / i.resolution) * S)
        try:
            r = yaml.safe_load(ROUTE.read_text())
            pts = [px(*p) for p in r["route"]]
            d.line(pts, fill=(108, 194, 138), width=3)
            hx, hy = px(*r["home"][:2])
            d.ellipse((hx - 7, hy - 7, hx + 7, hy + 7), fill=(108, 194, 138))
        except (OSError, KeyError, TypeError, yaml.YAMLError):
            pass
        p = ros.pose()
        if p:
            x, y = px(p[0], p[1])
            d.ellipse((x - 8, y - 8, x + 8, y + 8), fill=(245, 184, 61))
            d.line((x, y, x + 18 * math.cos(p[2]), y - 18 * math.sin(p[2])), fill=(226, 59, 50), width=4)
    out = io.BytesIO()
    img.save(out, "PNG")
    return out.getvalue()


async def map_png(req):
    now = time.monotonic()
    if now - _map_cache["t"] > 1.5:
        _map_cache["png"] = await asyncio.get_running_loop().run_in_executor(None, render_map)
        _map_cache["t"] = now
    return web.Response(body=_map_cache["png"], content_type="image/png", headers={"Cache-Control": "no-store"})


async def tell() -> None:
    while True:
        await asyncio.sleep(0.2)
        for ws in list(clients):
            try:
                await asyncio.wait_for(ws.send_json(status(ws)), 0.5)
            except Exception:
                pass


async def main() -> None:
    global ros
    ros = Ros()
    app = web.Application()
    app.router.add_get("/", lambda r: web.FileResponse(HERE / "page.html", headers={"Cache-Control": "no-store"}))
    app.router.add_get("/ws", socket_)
    app.router.add_get("/cam", cam)
    app.router.add_get("/map.png", map_png)
    app["cam"] = Camera()
    run = web.AppRunner(app)
    await run.setup()
    while True:                                          # Tailscale may come up after us at boot
        ip = subprocess.run(["tailscale", "ip", "-4"], capture_output=True, text=True).stdout.strip()
        try:
            if ip:
                await web.TCPSite(run, ip, PORT).start()
                break
        except OSError as e:
            print("waiting for the network:", e, flush=True)
        await asyncio.sleep(3)
    print(f"control page on http://{ip}:{PORT}", flush=True)
    await tell()


if __name__ == "__main__":
    asyncio.run(main())
