"""Blackwing operator screen: the picking cell in a browser.

The MuJoCo simulation runs here in real time (100 Hz) exactly as in arm_cell.py;
this module only adds a web front end:
    GET  /            the operator screen (web/index.html, three.js)
    GET  /scene.json  geometry of every visible geom (once per page load)
    GET  /meshes.bin  the arm's meshes: float32 positions + normals
    WS   /ws          60 Hz: body poses + guard status + black-box records + QNX processes;
                      the page sends back button presses ({"key": "4"}, same keys as the window)

    python sim/web_ui.py --guard listen:47002 --planner qnx
then open http://127.0.0.1:8765
"""
import argparse
import asyncio
import json
import os
import threading
import time

import mujoco
import numpy as np
from aiohttp import web, WSMsgType

import arm_cell as ac

WEB = os.path.join(ac.HERE, "web")
GT = mujoco.mjtGeom
TYPES = {GT.mjGEOM_SPHERE: "sphere", GT.mjGEOM_CAPSULE: "capsule", GT.mjGEOM_ELLIPSOID: "ellipsoid",
         GT.mjGEOM_CYLINDER: "cylinder", GT.mjGEOM_BOX: "box", GT.mjGEOM_MESH: "mesh"}


def export_scene(cell):
    """Visible geoms (collision-only and our own overlay geoms skipped: the page draws those
    itself) and a binary blob with the meshes, shared by the real and the ghost arm."""
    m, ids = cell.m, cell.ids
    ghost = set(int(g) for g in ids.ghost_geoms)
    arm_root = m.body_rootid[ids.hand]
    blob, mesh_index = bytearray(), {}
    geoms = []
    for g in range(m.ngeom):
        b = int(m.geom_bodyid[g])
        if m.geom_group[g] == 3 or int(m.geom_type[g]) not in TYPES:
            continue
        if b == 0 and m.geom_contype[g] == 0 and m.geom_conaffinity[g] == 0:
            continue  # zones, movement space, stripes: redrawn in the browser
        rgba = m.mat_rgba[m.geom_matid[g]] if m.geom_matid[g] >= 0 else m.geom_rgba[g]
        if g in ghost:
            role = "ghost"
        elif m.body_rootid[b] == arm_root:
            role = "arm"
        else:
            name = m.body(b).name
            role = "box" if name.startswith("box") else ("person" if name == "person" else ("belt" if name == "belt" else "static"))
        if rgba[3] == 0 and role != "ghost":
            continue
        e = {"id": g, "body": b, "type": TYPES[int(m.geom_type[g])], "size": m.geom_size[g].round(5).tolist(),
             "pos": m.geom_pos[g].round(5).tolist(), "quat": m.geom_quat[g].round(6).tolist(),
             "rgba": [round(float(x), 3) for x in rgba], "role": role}
        if e["type"] == "mesh":
            mid = int(m.geom_dataid[g])
            key = m.mesh(mid).name.removeprefix("arm_").removeprefix("ghost_")
            if key not in mesh_index:
                va, vn = m.mesh_vertadr[mid], m.mesh_vertnum[mid]
                fa, fn = m.mesh_faceadr[mid], m.mesh_facenum[mid]
                na = m.mesh_normaladr[mid]
                faces = m.mesh_face[fa:fa + fn]
                fnorm = m.mesh_facenormal[fa:fa + fn]
                pos = m.mesh_vert[va:va + vn][faces].reshape(-1, 3).astype(np.float32)
                nor = m.mesh_normal[na:na + m.mesh_normalnum[mid]][fnorm].reshape(-1, 3).astype(np.float32)
                mesh_index[key] = {"offset": len(blob), "count": int(pos.shape[0])}
                blob += pos.tobytes() + nor.tobytes()
            e["mesh"] = key
        geoms.append(e)
    allow, deny = ac.load_space()
    scene = {"geoms": geoms, "meshes": mesh_index, "nbody": int(m.nbody),
             "space": {"allow": allow, "deny": deny}, "base": ac.BASE.tolist(),
             "links": [int(b) for b in ids.links],
             "rules": {"stop_m": 0.30, "warn_m": 0.60}, "person_body": int(ac.mujoco.mj_name2id(
                 m, mujoco.mjtObj.mjOBJ_BODY, "person"))}
    for line in open(ac.RULES_FILE):
        tok = line.split("#")[0].split("=")
        if len(tok) == 2 and tok[0].strip() in ("person.stop_m", "person.warn_m"):
            scene["rules"][tok[0].strip().split(".")[1]] = float(tok[1])
    return scene, bytes(blob)


class Hub:
    """Runs the cell on its own thread at 100 Hz and publishes snapshots."""

    def __init__(self, args):
        self.cell = ac.Cell(args.guard, args.planner, args.chaos_port)
        self.where = "QNX 8.0 on QEMU" if args.planner == "qnx" else "this Mac (no QNX)"
        accel = os.path.join(os.environ.get("BW_HOME", os.path.expanduser("~/.blackwing")), "targets/blackwing/accel")   # written by blackwing_target.sh boot
        if args.planner == "qnx" and os.path.exists(accel):
            self.where += " (hvf)" if "hvf" in open(accel).read() else " (emulated)"
        self.scene, self.blob = export_scene(self.cell)
        self.lock = threading.Lock()
        self.keys = []
        self.snapshot = None
        self.events = []          # (index, line)
        self.n_events = 0
        threading.Thread(target=self._run, daemon=True).start()

    def press(self, k):
        with self.lock:
            self.keys.append(k)

    def _run(self):
        cell = self.cell
        t_sim = time.perf_counter()
        last_pub = 0.0
        while True:
            ticks = 0
            while t_sim <= time.perf_counter() and ticks < 10:
                with self.lock:
                    keys, self.keys = self.keys, []
                for k in keys:
                    cell.key(ord(k))
                cell.tick()
                t_sim += ac.CTRL_DT
                ticks += 1
            if ticks == 10:
                t_sim = time.perf_counter()
            if time.perf_counter() - last_pub > 1 / 60:
                self._publish()
                last_pub = time.perf_counter()
            delay = t_sim - time.perf_counter()
            if delay > 0:
                time.sleep(delay)

    def _publish(self):
        cell, d = self.cell, self.cell.d
        s = cell.status
        rep = s.get("reply") or {}
        ev = cell.guard.events
        if ev:
            new, cell.guard.events = list(ev), []
        else:
            new = []
        chaos = cell.chaos
        snap = {
            "t": round(d.time, 3),
            "xpos": d.xpos.round(4).ravel().tolist(),
            "xquat": d.xquat.round(5).ravel().tolist(),
            "mode": s["mode"], "reason": s["reason"],
            "reason_code": int(rep.get("reason", -1)) if rep else -1,
            "dist": round(float(s.get("dist", 0)), 3),
            "loop_us": round(float(s.get("loop_us", 0)), 1),
            "rtt_ms": round(float(s.get("rtt", 0)), 2),
            "planner": s.get("planner", "?"), "look": cell.planner_look,
            "planner_age_ms": round(float(rep.get("planner_age_ms", 0)), 1),
            "jitter_us": round(float(rep.get("jitter_us", 0)), 1),
            "tip": np.asarray(rep.get("tip", [0, 0, 0])).round(4).tolist(),
            "wanted": np.asarray(rep.get("proposal_tip", [0, 0, 0])).round(4).tolist(),
            "bb": int(rep.get("bb_records", 0)), "space_blocks": int(rep.get("space_blocks", 0)),
            "estops": int(rep.get("estops", 0)), "rejects": int(rep.get("rejects", 0)),
            "estop_pressed": cell.estop_pressed, "picked": cell.picked, "misses": cell.guard.misses,
            "where": self.where, "qnx": cell.chaos is not None,
            "hog": bool(chaos and chaos.hog), "chaos_last": chaos.last if chaos else "",
            "tricked": bool(getattr(chaos, "tricked", False)) if chaos else cell.planner.tricked,
            "foreign": cell.guard.foreign, "bypassed": time.perf_counter() - cell.guard.foreign_t < 0.3,
            "ps": chaos.ps if chaos else [], "ps_age": round(time.perf_counter() - chaos.ps_t, 1) if chaos else None,
            "secpol": chaos.secpol_on if chaos else None, "denials": chaos.secpol_denials if chaos else [],
        }
        with self.lock:
            for line in new:
                self.events.append((self.n_events, line))
                self.n_events += 1
            del self.events[:-200]
            self.snapshot = snap


async def main(args):
    hub = Hub(args)
    app = web.Application()

    async def index(_):
        return web.FileResponse(os.path.join(WEB, "index.html"), headers={"Cache-Control": "no-store"})

    async def scene(_):
        return web.json_response(hub.scene)

    async def meshes(_):
        return web.Response(body=hub.blob, content_type="application/octet-stream")

    async def ws_handler(request):
        # Browsers do not apply the same-origin rule to WebSockets: without this, any page open
        # in the browser could press the operator's buttons. Tools (no Origin header) may connect.
        origin = request.headers.get("Origin")
        if origin and origin.split("://")[-1] not in (request.host, f"127.0.0.1:{args.http_port}", f"localhost:{args.http_port}"):
            return web.Response(status=403, text="foreign origin")
        ws = web.WebSocketResponse(heartbeat=10)
        await ws.prepare(request)
        sent_ev = max(0, hub.n_events - 40)

        async def reader():
            async for msg in ws:
                if msg.type == WSMsgType.TEXT:
                    try:
                        k = json.loads(msg.data).get("key", "")
                    except ValueError:
                        continue
                    if isinstance(k, str) and len(k) == 1 and k in "0123456789b":
                        hub.press(k)

        task = asyncio.create_task(reader())
        try:
            while not ws.closed:
                with hub.lock:
                    snap = hub.snapshot
                    evs = [line for (i, line) in hub.events if i >= sent_ev]
                    sent_ev = hub.n_events
                if snap is not None:
                    await ws.send_str(json.dumps({**snap, "events": evs}))
                await asyncio.sleep(1 / 60)
        except (ConnectionResetError, RuntimeError):
            pass
        finally:
            task.cancel()
        return ws

    app.router.add_get("/", index)
    app.router.add_get("/scene.json", scene)
    app.router.add_get("/meshes.bin", meshes)
    app.router.add_get("/ws", ws_handler)
    app.router.add_static("/", WEB)
    runner = web.AppRunner(app)
    await runner.setup()
    await web.TCPSite(runner, "127.0.0.1", args.http_port).start()
    print(f"operator screen: http://127.0.0.1:{args.http_port}", flush=True)
    while True:
        await asyncio.sleep(3600)


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--guard", default="127.0.0.1:47001")
    ap.add_argument("--planner", choices=["sim", "qnx"], default="sim")
    ap.add_argument("--chaos-port", type=int, default=47004)
    ap.add_argument("--http-port", type=int, default=8765)
    asyncio.run(main(ap.parse_args()))
