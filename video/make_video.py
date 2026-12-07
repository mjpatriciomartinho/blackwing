"""Record, voice and assemble the Blackwing demo video (video/SCRIPT.md).

Everything recorded is live: the operator screen driven by the QNX target, a terminal replaying
output captured from the target a moment before, the latest evidence report. Pages are captured
with Chrome's screencast (headless, nothing appears on screen); the operator screen's sound
effects are logged by the page and re-synthesised here; the narration comes from ElevenLabs.

Start Blackwing first (./run_qnx.sh), then:
    python video/make_video.py                 # everything -> video/out/blackwing_demo.mp4
    python video/make_video.py --voice-only    # just (re)generate the narration and check timing

ElevenLabs key: ELEVENLABS_API_KEY in the environment (only needed for lines not yet in work/vo).
"""
import argparse
import asyncio
import base64
import glob
import hashlib
import http.server
import json
import os
import shutil
import subprocess
import threading
import time
import urllib.request

import numpy as np
from playwright.async_api import async_playwright

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.dirname(HERE)
# frames are heavy (~1 GB per minute): BLACKWING_VIDEO_DIR puts the work and the output elsewhere
BASE = os.environ.get("BLACKWING_VIDEO_DIR", HERE)
WORK = os.path.join(BASE, "work")
OUT = os.path.join(BASE, "out")
SR = 48000
FPS = 30
W, H = 1920, 1080
UI = "http://127.0.0.1:8765"
SERVE_PORT = 8766
VOICE = {"id": "qSeXEcewz7tA0Q0qk9fH", "model": "eleven_multilingual_v2",
         "settings": {"stability": 0.5, "similarity_boost": 0.75, "style": 0.15, "speed": 0.96}}

TOUR_LEAD = 1.0     # seconds of the operator screen before the tour starts
TERM_LEAD = 0.4
# (segment, duration or None, [(time in the segment, narration)])
TIMELINE = [
    ("law", 25.0, [
        (0.6, "From January 2027, the EU Machinery Regulation sets new rules for machines driven by AI."),
        (8.1, "The machine has to stay inside its movement space,"),
        (11.2, "be correctable at all times,"),
        (13.4, "record its safety decisions,"),
        (15.5, "and resist corruption."),
        (17.5, "But AI models get fooled. They hang. They crash."),
        (21.8, "Blackwing is how you meet those rules, on QNX."),
    ]),
    ("arch", 22.0, [
        (0.5, "Three QNX processes. The AI runs at low priority, and can only propose a move."),
        (6.7, "A safety guard, at real-time priority seventy, checks every proposal against fixed rules, in microseconds."),
        (14.1, "And only the motor driver can move the arm. QNX's security policy lets the AI talk to the guard, and nothing else."),
    ]),
    ("tour", 86.0 + TOUR_LEAD, [(TOUR_LEAD + t, s) for t, s in [
        (0.3, "Here's the cell. An operator works in the striped area, where the arm must never go. The ghost is what the AI wants. The white arm is what the guard allows."),
        (9.5, "One: stay inside the movement space. We trick the AI: the operator needs that box, hand it over."),
        (16.0, "It falls for it: the ghost reaches for the operator. The guard doesn't: the real arm stops at the edge."),
        (25.7, "Two: correctable at all times, even when the AI fails."),
        (30.0, "Now the AI hangs. Look at its card: no answer. After a quarter of a second of silence, the guard holds the arm."),
        (38.4, "Next, four processes take the whole CPU. The AI, at priority ten, starves. The guard, at seventy, keeps deciding in microseconds."),
        (48.6, "And the emergency stop is immediate, and latched until an operator resets it."),
        (54.0, "Three: resist corruption. The AI attacks the system itself, as root."),
        (59.6, "It tries to re-arm the cell, to reach the motor driver, and to open the network. QNX refuses all three. The AI has one channel: to the guard."),
        (69.8, "Four: record every decision."),
        (72.6, "Look at the black box: every decision, chained with SHA-256. Change one record, and the chain breaks."),
        (80.8, "The AI proposes. The guard decides. QNX enforces it."),
    ]]),
    ("terminal", 14.5, [(TERM_LEAD + t, s) for t, s in [
        (0.1, "And it's all real QNX 8.0."),
        (2.7, "Each process has its own priority, and its own security type."),
        (6.7, "The guard is also a device: any shell can stop the machine."),
        (10.9, "And QNX logs every attempt it refused."),
    ]]),
    ("report", 18.5, [
        (0.5, "An evidence kit runs the whole fault battery, and writes the report a manufacturer can put in its technical file: one section per requirement."),
        (10.3, "Forty-eight of forty-eight checks pass."),
        (13.2, "And it caught three real bugs in our own guard. All fixed."),
    ]),
    ("end", 7.5, [(0.6, "Blackwing: technical measures and evidence for AI in machines, built on QNX.")]),
]
TERMINAL = [  # (time, command shown, command run)
    (0.0, "uname -a", "uname -a"),
    (2.3, 'pidin -F "%a %N %h %p %_" | grep -E "planner|guard|drive"',
     'pidin -F "%a %N %h %p %_" | head -1; pidin -F "%a %N %h %p %_" | grep -E "planner|guard|drive"'),
    (6.6, 'echo stop > /dev/guard/control; grep -E "^(mode|reason)" /dev/guard/state',
     'echo stop > /dev/guard/control; sleep 0.2; grep -E "^(mode|reason)" /dev/guard/state'),
    (10.6, 'grep "type:ai_t" /dev/secpolgenerate/errors | tail -3', 'grep "type:ai_t" /dev/secpolgenerate/errors | tail -3'),
]


def ssh(cmd):
    key = os.environ.get("BW_SSH_KEY", os.path.join(os.environ.get("BW_HOME", os.path.expanduser("~/.blackwing")), "ssh/id_ed25519"))
    return subprocess.run(["ssh", "-i", key, "-p", os.environ.get("QNX_PORT", "2224"), "-o", "StrictHostKeyChecking=no",
                           "-o", "UserKnownHostsFile=/dev/null", "-o", "LogLevel=ERROR", "-o", "BatchMode=yes",
                           "root@127.0.0.1", cmd], capture_output=True, text=True, timeout=30).stdout


# ----------------------------------------------------------------------------- narration

def api_key():
    key = os.environ.get("ELEVENLABS_API_KEY")
    if not key:
        raise SystemExit("set ELEVENLABS_API_KEY (narration lines already generated are cached in work/vo)")
    return key


def decode(path):
    raw = subprocess.run(["ffmpeg", "-v", "error", "-i", path, "-f", "f32le", "-ac", "1", "-ar", str(SR), "-"],
                         capture_output=True, check=True).stdout
    return np.frombuffer(raw, np.float32).copy()


def voice_line(text, key):
    os.makedirs(os.path.join(WORK, "vo"), exist_ok=True)
    h = hashlib.sha1((json.dumps(VOICE, sort_keys=True) + text).encode()).hexdigest()[:16]
    path = os.path.join(WORK, "vo", f"{h}.mp3")
    if not os.path.exists(path):
        req = urllib.request.Request(
            f"https://api.elevenlabs.io/v1/text-to-speech/{VOICE['id']}?output_format=mp3_44100_128",
            data=json.dumps({"text": text, "model_id": VOICE["model"], "voice_settings": VOICE["settings"]}).encode(),
            headers={"xi-api-key": key(), "Content-Type": "application/json", "Accept": "audio/mpeg"})
        with urllib.request.urlopen(req, timeout=120) as r:
            open(path, "wb").write(r.read())
    a = decode(path)
    # trim silence at the ends so the timing in TIMELINE is where the words start
    idx = np.where(np.abs(a) > 0.01)[0]
    return a[max(0, idx[0] - 480): idx[-1] + 2400] if len(idx) else a


def narration():
    """Generate every line; check that each one ends before the next starts."""
    cache = {}
    key = lambda: cache.setdefault("k", api_key())
    lines, ok = {}, True
    for seg, dur, vo in TIMELINE:
        for i, (t, text) in enumerate(vo):
            a = voice_line(text, key)
            lines[(seg, i)] = a
            nxt = vo[i + 1][0] if i + 1 < len(vo) else (dur or 1e9)
            length = len(a) / SR
            flag = "" if t + length <= nxt - 0.15 else "   <-- OVERLAPS the next line"
            ok &= not flag
            print(f"  {seg:8s} {t:6.1f}s  {length:4.1f}s  {text[:70]}{flag}")
    return lines, ok


# ----------------------------------------------------------------------------- sound effects

def tone(freq, dur, kind="sine", gain=0.12, slide=0.0):
    n = int(dur * SR)
    t = np.arange(n) / SR
    f = freq * (slide ** (t / dur)) if slide else np.full(n, float(freq))
    ph = 2 * np.pi * np.cumsum(f) / SR
    if kind == "sine":
        w = np.sin(ph)
    elif kind == "square":
        w = np.sign(np.sin(ph)) * 0.6
    elif kind == "triangle":
        w = 2 / np.pi * np.arcsin(np.sin(ph))
    else:  # sawtooth
        w = ((ph / (2 * np.pi)) % 1.0) * 2 - 1
        w *= 0.6
    env = np.minimum(1.0, t / 0.012) * np.exp(-np.maximum(0, t - 0.012) / max(dur / 5, 1e-3))
    return (w * env * gain).astype(np.float32)


SFX = {  # same as sfx() in sim/web/app.js: (delay, freq, dur, type, gain, slide)
    "STOP": [(0, 880, .16, "square", .07, 0), (.18, 660, .22, "square", .07, 0)],
    "HOLD": [(0, 220, .25, "triangle", .14, 0)],
    "RUN": [(0, 523, .12, "sine", .08, 0), (.1, 784, .18, "sine", .08, 0)],
    "SLOW": [(0, 440, .14, "triangle", .09, 0)],
    "DENIED": [(0, 150, .35, "sawtooth", .09, .6), (0, 1200, .05, "square", .05, 0)],
    "BYPASSED": [(i * .15, 1000, .09, "square", .08, 0) for i in range(4)],
    "LOST": [(i * .15, 1000, .09, "square", .08, 0) for i in range(4)],
    "caption": [(0, 1500, .04, "sine", .03, 0)],
}


def add(buf, at, a, gain=1.0):
    i = int(at * SR)
    if i >= len(buf):
        return
    a = a[: len(buf) - i]
    buf[i: i + len(a)] += a * gain


# ----------------------------------------------------------------------------- recording

class Recorder:
    def __init__(self, ctx):
        self.ctx = ctx

    async def record(self, name, url, duration, start=None, setup=None):
        d = os.path.join(WORK, "frames", name)
        shutil.rmtree(d, ignore_errors=True)
        os.makedirs(d)
        page = await self.ctx.new_page()
        await page.goto(url)
        if setup:
            await setup(page)
        cdp = await self.ctx.new_cdp_session(page)
        frames = []

        def on_frame(e):
            path = os.path.join(d, f"{len(frames):06d}.jpg")
            open(path, "wb").write(base64.b64decode(e["data"]))
            frames.append((e["metadata"]["timestamp"], path))
            asyncio.ensure_future(cdp.send("Page.screencastFrameAck", {"sessionId": e["sessionId"]}))

        cdp.on("Page.screencastFrame", on_frame)
        await cdp.send("Page.startScreencast", {"format": "jpeg", "quality": 92, "maxWidth": W, "maxHeight": H})
        t0 = time.time()
        if start:
            await start(page, t0)
        while time.time() - t0 < duration:
            await asyncio.sleep(0.05)
        await cdp.send("Page.stopScreencast")
        sfx = await page.evaluate("window.__sfxLog || []")
        await page.close()
        print(f"  {name}: {len(frames)} frames in {duration:.1f} s ({len(frames) / duration:.0f} fps)")
        return {"name": name, "t0": t0, "dur": duration, "frames": frames, "sfx": sfx}


async def press(page, key, at):
    await asyncio.sleep(max(0, at - time.time()))
    await page.keyboard.press(key)


async def record_all(report, only=None):
    srv = http.server.ThreadingHTTPServer(
        ("127.0.0.1", SERVE_PORT), lambda *a: http.server.SimpleHTTPRequestHandler(*a, directory=WORK))
    threading.Thread(target=srv.serve_forever, daemon=True).start()
    for f in glob.glob(os.path.join(HERE, "pages", "*.html")):
        shutil.copy(f, WORK)
    shutil.copytree(os.path.dirname(report), os.path.join(WORK, "report"), dirs_exist_ok=True)
    dur = {name: d for name, d, _ in TIMELINE}
    segs = []
    want = lambda name: not only or name in only
    async with async_playwright() as p:
        b = await p.chromium.launch(args=["--use-gl=angle", "--use-angle=metal", "--ignore-gpu-blocklist"])
        ctx = await b.new_context(viewport={"width": W, "height": H}, device_scale_factor=1)
        rec = Recorder(ctx)

        async def wait_fonts(page):
            await page.evaluate("document.fonts.ready")
            await asyncio.sleep(0.8)

        async def page_start(page, t0):
            await page.evaluate("window.__start()")
        for name in ("law", "arch"):
            if want(name): segs.append(await rec.record(name, f"http://127.0.0.1:{SERVE_PORT}/{name}.html", dur[name],
                                                       setup=wait_fonts, start=page_start))

        async def ui_ready(page):
            await page.wait_for_function("window.__test && document.querySelector('#b-mode').textContent.length > 0",
                                         timeout=20000)
            await page.keyboard.press("m")      # no audio in headless anyway; the log still records
            await page.evaluate("document.getElementById('cap-sound').textContent = ''")
            for _ in range(60):                 # start from normal work, not from a stop
                if await page.evaluate("document.querySelector('#b-mode').textContent") == "RUN":
                    break
                await asyncio.sleep(0.5)
            await asyncio.sleep(2.0)

        async def tour(page, t0):
            asyncio.ensure_future(press(page, "v", t0 + TOUR_LEAD))
        if want("tour"): segs.append(await rec.record("tour", UI, dur["tour"], setup=ui_ready, start=tour))

        # the terminal: run the commands on the target now, replay them on screen
        steps = []
        for at, shown, run in (TERMINAL if want("terminal") else []):
            steps.append({"at": at, "cmd": shown, "out": ssh(run)})
        if want("terminal"):
            ssh("echo reset > /dev/guard/control")
        if want("terminal"): json.dump({"title": "ssh root@blackwing  ·  QNX 8.0, QEMU aarch64le", "steps": steps,
                   "note": "output captured from the target while recording"},
                  open(os.path.join(WORK, "terminal.json"), "w"))

        async def term_start(page, t0):
            await asyncio.sleep(max(0, t0 + TERM_LEAD - time.time()))
            await page.evaluate("window.__start()")
        if want("terminal"): segs.append(await rec.record("terminal", f"http://127.0.0.1:{SERVE_PORT}/terminal.html", dur["terminal"],
                                     setup=wait_fonts, start=term_start))

        async def report_scroll(page, t0):
            # (at, element, offset): glide to each section
            plan = [(2.6, "h2", -30), (9.6, "h1", -40), (12.9, "#T1", -20)]
            js = """([sel, off, ms]) => new Promise((res) => {
                const el = sel === 'h2' ? document.querySelectorAll('h2')[0] : document.querySelector(sel);
                const y0 = scrollY, y1 = el.getBoundingClientRect().top + scrollY + off, t0 = performance.now();
                (function step(now) { const k = Math.min(1, (now - t0) / ms), e = k < .5 ? 2*k*k : 1 - (-2*k+2)**2/2;
                  scrollTo(0, y0 + (y1 - y0) * e); k < 1 ? requestAnimationFrame(step) : res(); })(t0); })"""

            async def go():
                for at, sel, off in plan:
                    await asyncio.sleep(max(0, t0 + at - time.time()))
                    await page.evaluate(js, [sel, off, 1400])
            asyncio.ensure_future(go())
        async def report_setup(page):
            # readable at 1080p: zoom, with fixed margins (the page's own margins are in vw, which zoom ignores)
            await page.evaluate("document.body.style.zoom = '1.3'; document.body.style.padding = '36px 70px 80px'")
            await wait_fonts(page)
        if want("report"): segs.append(await rec.record("report", f"http://127.0.0.1:{SERVE_PORT}/report/report.html", dur["report"],
                                     setup=report_setup, start=report_scroll))
        if want("end"): segs.append(await rec.record("end", f"http://127.0.0.1:{SERVE_PORT}/card.html?mode=end", dur["end"]))
        await b.close()
    srv.shutdown()
    if only:   # keep the other segments of the last recording
        new = {s["name"]: s for s in segs}
        segs = [new.get(s["name"], s) for s in json.load(open(os.path.join(WORK, "segments.json")))]
    json.dump(segs, open(os.path.join(WORK, "segments.json"), "w"))
    return segs


# ----------------------------------------------------------------------------- assembly

def assemble(segs, lines):
    os.makedirs(OUT, exist_ok=True)
    concat = []
    offset, offsets = 0.0, {}
    for s in segs:
        offsets[s["name"]] = offset
        fr = [(ts - s["t0"], p) for ts, p in s["frames"] if ts - s["t0"] < s["dur"]]
        if not fr:
            continue
        fr[0] = (0.0, fr[0][1])          # the first frame covers the start of the segment
        for i, (t, p) in enumerate(fr):
            t_next = fr[i + 1][0] if i + 1 < len(fr) else s["dur"]
            concat.append(f"file '{p}'\nduration {max(t_next - t, 0.001):.4f}")
        offset += s["dur"]
    concat.append(f"file '{fr[-1][1]}'")
    open(os.path.join(WORK, "frames.txt"), "w").write("\n".join(concat) + "\n")
    total = offset
    video = os.path.join(WORK, "video.mp4")
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-f", "concat", "-safe", "0", "-i", os.path.join(WORK, "frames.txt"),
                    "-vf", f"fps={FPS},scale={W}:{H}:flags=lanczos,format=yuv420p", "-c:v", "libx264", "-preset", "slow",
                    "-crf", "17", "-t", f"{total:.3f}", video], check=True)

    mix = np.zeros(int((total + 1) * SR), np.float32)
    voice = np.zeros_like(mix)
    for seg, _, vo in TIMELINE:
        for i, (t, _) in enumerate(vo):
            add(voice, offsets[seg] + t, lines[(seg, i)])
    peak = np.max(np.abs(voice)) or 1.0
    voice *= 0.85 / peak
    sfx = np.zeros_like(mix)
    for s in segs:
        for ts, kind in s["sfx"]:
            for delay, f, d, typ, g, sl in SFX.get(kind, []):
                add(sfx, offsets[s["name"]] + ts - s["t0"] + delay, tone(f, d, typ, g, sl))
    # duck the effects under the voice
    env = np.convolve(np.abs(voice), np.ones(int(0.15 * SR)) / (0.15 * SR), mode="same")
    duck = 1.0 - 0.55 * np.clip(env / 0.05, 0, 1)
    mix = voice + sfx * 2.2 * duck
    mix = np.tanh(mix * 1.1) / 1.1
    wav = os.path.join(WORK, "audio.f32")
    mix.astype(np.float32).tofile(wav)
    out = os.path.join(OUT, "blackwing_demo.mp4")
    subprocess.run(["ffmpeg", "-y", "-v", "error", "-i", video, "-f", "f32le", "-ar", str(SR), "-ac", "1", "-i", wav,
                    "-filter_complex", "[1:a]loudnorm=I=-16:TP=-1.5:LRA=11,aformat=channel_layouts=stereo[a]",
                    "-map", "0:v", "-map", "[a]", "-c:v", "copy", "-c:a", "aac", "-b:a", "192k", "-ar", str(SR),
                    "-t", f"{total:.3f}", "-movflags", "+faststart", out], check=True)
    print(f"\n{out}  ({total:.1f} s)")
    for name, o in offsets.items():
        print(f"  {int(o // 60)}:{o % 60:04.1f}  {name}")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--voice-only", action="store_true")
    ap.add_argument("--reassemble", action="store_true", help="reuse the last recording (work/segments.json)")
    ap.add_argument("--redo", help="re-record only these segments (comma-separated) and keep the rest, e.g. report")
    a = ap.parse_args()
    os.makedirs(WORK, exist_ok=True)
    print("narration:")
    lines, ok = narration()
    if not ok:
        print("some lines are too long for their slot: shorten them or move them in TIMELINE")
    if a.voice_only:
        return
    reports = sorted(glob.glob(os.path.join(ROOT, "evidence", "*", "report.html")))
    if not reports:
        raise SystemExit("no evidence report: run tools/evidence_kit.py first")
    if a.reassemble:
        segs = json.load(open(os.path.join(WORK, "segments.json")))
    else:
        print("recording:")
        segs = asyncio.run(record_all(reports[-1], set(a.redo.split(",")) if a.redo else None))
    assemble(segs, lines)


if __name__ == "__main__":
    main()
