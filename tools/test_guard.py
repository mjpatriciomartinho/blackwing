"""Regression tests for the guard's decision, without QNX and without the simulator.

    python tools/test_guard.py

Builds guard/guard.c for this machine with the address and undefined-behaviour sanitizers, then
plays the simulator's part over UDP: it sends arm states (and the proposal a planner would make)
and checks what the guard commands. One fresh guard process per test. This covers the rules of
the decision; what QNX adds (priorities, message passing, the security policy) is tested on the
target by tools/evidence_kit.py.
"""
import math
import os
import random
import socket
import struct
import subprocess
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from bbverify import verify  # noqa: E402

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
STATE_FMT = "<II d 7d 7d d d II"                # state_msg, guard/protocol.h
CMD_FMT = "<II 7d II d 7d IIII ddd 3d 3d IIII"  # cmd_msg
STATE_MAGIC, CMD_MAGIC = 0x42575354, 0x4257434D
SIM_PLANNER, ESTOP, RESET = 1, 4, 8
RUN, SLOW, STOP, HOLD = 0, 1, 2, 3
OK, NEAR, IN_ZONE, BAD, STALE, _, OUTSIDE, ESTOPPED = range(8)
# joint poses from the simulator's inverse kinematics (sim/arm_cell.py --dump-waypoints)
ABOVE_PICK = [1.570795, 0.098677, 0.000002, -1.951475, 0.0, 2.050149, -0.785396]
ABOVE_BIN = [-0.674741, 0.581259, 0.0, -1.862974, 0.0, 2.444226, -1.460041]
OPERATOR = [-2.736701, 0.882038, 0.0, -1.183521, 0.0, 2.065562, -2.847300]
PORT = 47191
NAN = float("nan")


def lerp(a, b, k):
    return [x + (y - x) * k for x, y in zip(a, b)]


class Guard:
    """A guard process and the simulator's end of its UDP link."""

    def __init__(self, exe, work, rules=None):
        self.bb = os.path.join(work, f"bb{time.time_ns()}.log")
        self.p = subprocess.Popen([exe, "--port", str(PORT), "--rules", rules or os.path.join(ROOT, "rules.conf"),
                                   "--blackbox", self.bb], stderr=subprocess.PIPE, text=True)
        self.s = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.s.settimeout(0.3)
        self.seq, self.t = 0, 0.0
        for _ in range(40):          # wait until it listens
            if self.send(ABOVE_PICK) is not None:
                break
        self.seq, self.t = 0, 0.0    # seq 0: the guard starts over from the next state

    def send(self, q, proposal=None, hand=2.0, age=0.0, flags=0):
        """One state in, one command out (None: the guard did not answer)."""
        pkt = struct.pack(STATE_FMT, STATE_MAGIC, self.seq, self.t, *q, *(proposal or q), hand, age, flags | SIM_PLANNER, 0)
        self.seq += 1
        self.t += 0.01
        self.s.sendto(pkt, ("127.0.0.1", PORT))
        while True:
            try:
                data = self.s.recv(2048)
            except socket.timeout:
                return None
            if len(data) == 240 and struct.unpack("<I", data[:4])[0] == CMD_MAGIC:
                f = struct.unpack(CMD_FMT, data)
                return {"cmd": list(f[2:9]), "mode": f[9], "reason": f[10], "tip": list(f[26:29]),
                        "wanted": list(f[29:32]), "estops": f[34]}

    def tip(self, q):
        """Forward kinematics, asked from a throwaway exchange (the guard reports the tip of q)."""
        return self.send(q)["tip"]

    def close(self):
        self.p.terminate()
        err = self.p.communicate(timeout=5)[1]
        self.s.close()
        return self.p.returncode, err


RESULTS = []


def check(name, ok, detail=""):
    ok = bool(ok)
    RESULTS.append(ok)
    print(f"  {'ok  ' if ok else 'FAIL'} {name}{'  (' + detail + ')' if detail and not ok else ''}")


def moved(a, b):
    return max(abs(x - y) for x, y in zip(a, b))


def tests(exe, work):
    def guard(rules=None):
        return Guard(exe, work, rules)

    def done(g, name):
        rc, err = g.close()
        check(f"{name}: no sanitizer report, clean exit", "ERROR: " not in err and "runtime error" not in err and rc == 0,
              err[-400:])

    print("normal work, people, planner faults")
    g = guard()
    r = g.send(ABOVE_PICK)
    check("valid proposal: RUN", r and (r["mode"], r["reason"]) == (RUN, OK), str(r))
    target = lerp(ABOVE_PICK, ABOVE_BIN, 0.15)
    r0 = g.send(ABOVE_PICK, target)
    r1 = g.send(ABOVE_PICK, target)
    step = moved(r1["cmd"], r0["cmd"])
    check("speed limit: one 10 ms step is at most 2.0 rad/s x 0.01 s", 0 < step <= 0.02 + 1e-9, f"{step}")
    r = g.send(ABOVE_PICK, target, hand=0.45)
    check("person in the warning zone: SLOW", (r["mode"], r["reason"]) == (SLOW, NEAR), str(r))
    before = r["cmd"]
    r = g.send(ABOVE_PICK, target, hand=0.29)
    check("person in the protective zone: STOP, command frozen", (r["mode"], r["reason"]) == (STOP, IN_ZONE) and r["cmd"] == before)
    for name, hand in (("NaN", NAN), ("negative", -1.0), ("-inf", -math.inf)):
        r = g.send(ABOVE_PICK, target, hand=hand)
        check(f"person distance {name}: STOP (no valid reading is not 'nobody there')", r["mode"] == STOP and r["cmd"] == before, str(r))
    r = g.send(ABOVE_PICK, target, hand=math.inf)
    check("person distance +inf: RUN", r["mode"] == RUN)
    before = r["cmd"]
    for name, prop in (("NaN", [NAN] * 7), ("inf", [math.inf] + ABOVE_PICK[1:]), ("beyond a joint limit", [3.5] + ABOVE_PICK[1:]),
                       ("a jump of 1 rad", [ABOVE_PICK[0] - 1.0] + ABOVE_PICK[1:])):
        r = g.send(ABOVE_PICK, prop)
        check(f"proposal {name}: HOLD, command frozen", r["mode"] == HOLD and r["reason"] in (BAD, OUTSIDE) and r["cmd"] == before, str(r))
    r = g.send(ABOVE_PICK, OPERATOR)
    check("proposal in the operator area: HOLD, outside movement space", (r["mode"], r["reason"]) == (HOLD, OUTSIDE) and r["cmd"] == before, str(r))
    r = g.send(ABOVE_PICK, target, age=1.0)
    check("planner silent for 1 s: HOLD", (r["mode"], r["reason"]) == (HOLD, STALE) and r["cmd"] == before)
    done(g, "decision")

    print("emergency stop")
    g = guard()
    g.send(ABOVE_PICK)
    r = g.send(ABOVE_PICK, flags=ESTOP)
    check("button pressed: STOP", (r["mode"], r["reason"]) == (STOP, ESTOPPED))
    r = g.send(ABOVE_PICK)
    check("button released: still STOP (latched)", (r["mode"], r["reason"]) == (STOP, ESTOPPED))
    r = g.send(ABOVE_PICK, flags=ESTOP | RESET)
    check("reset while the button is pressed: still STOP", r["mode"] == STOP)
    r = g.send(ABOVE_PICK, flags=RESET)
    check("operator reset: RUN, one emergency stop counted", r["mode"] == RUN and r["estops"] == 1, str(r))
    done(g, "emergency stop")

    print("broken arm state")
    g = guard()
    g.send(ABOVE_PICK)
    check("joint positions NaN: no command at all (the drive brakes on silence)", g.send([NAN] * 7) is None)
    g.t = NAN
    check("sim time NaN: no command", g.send(ABOVE_PICK) is None)
    g.t = 1.0
    r = g.send(ABOVE_PICK)
    check("valid again: commands resume from where the arm is", r is not None and r["cmd"] == ABOVE_PICK, str(r))
    for _ in range(300):
        n = random.choice([0, 1, 3, 4, 100, 151, 152, 153, 240, 1500])
        g.s.sendto(bytes(random.getrandbits(8) for _ in range(n)), ("127.0.0.1", PORT))
    for _ in range(200):  # the right size and magic, random content
        g.s.sendto(struct.pack("<II", STATE_MAGIC, 1) + bytes(random.getrandbits(8) for _ in range(144)), ("127.0.0.1", PORT))
    time.sleep(0.2)
    g.s.settimeout(0.01)
    while True:
        try:
            g.s.recv(2048)
        except socket.timeout:
            break
    g.s.settimeout(0.3)
    g.seq = 0   # as a restarted simulator does
    check("700 garbage packets: the guard still answers", g.send(ABOVE_PICK) is not None)
    done(g, "broken input")

    print("the edge of the movement space")
    g = guard()
    # along the straight joint-space line from the bin to the operator: where does the tip leave
    # the space with the 2 cm margin (kM), and the space itself (kE)?
    # work_cell x >= -0.17, operator_area x <= -0.25 for y <= 0 (rules.conf)
    def x_at(k):
        return g.tip(lerp(ABOVE_BIN, OPERATOR, k))
    ks = [i / 400 for i in range(401)]
    tips = [x_at(k) for k in ks]
    kM = next(k for k, p in zip(ks, tips) if p[0] < -0.17 + 0.02)
    kE = next(k for k, p in zip(ks, tips) if p[0] < -0.17)
    check("found the margin and the edge on the way to the operator", 0 < kM < kE < 1, f"{kM} {kE}")
    g.close()

    g = guard()
    q = lerp(ABOVE_BIN, OPERATOR, kM - 0.02)
    goal = lerp(ABOVE_BIN, OPERATOR, kM + 0.6 * (kE - kM))  # inside the space, inside the margin band
    cmd, r = q, None
    for _ in range(200):
        r = g.send(cmd, goal)
        cmd = r["cmd"]
    tip = g.tip(cmd)
    check("target in the margin band: the command stops at the margin, HOLD", tip[0] >= -0.17 + 0.02 - 1e-9 and r["reason"] == OUTSIDE, f"{tip} {r}")
    g.close()

    # the arm starts already past the margin (as after a restart, or stricter rules)
    q_out = lerp(ABOVE_BIN, OPERATOR, kM + 0.3 * (kE - kM))
    g = guard()
    r = g.send(q_out, lerp(ABOVE_BIN, OPERATOR, kM + 0.8 * (kE - kM)))
    r = g.send(q_out, lerp(ABOVE_BIN, OPERATOR, kM + 0.8 * (kE - kM)))
    check("already past the margin, target further out: HOLD, no step", r["mode"] == HOLD and r["reason"] == OUTSIDE and r["cmd"] == q_out, str(r))
    back = lerp(ABOVE_BIN, OPERATOR, kM - 0.05)
    cmd = q_out
    for _ in range(100):
        r = g.send(cmd, back)
        cmd = r["cmd"]
    check("already past the margin, target back inside: it returns, RUN", r["mode"] == RUN and moved(cmd, back) < 1e-6, str(r))
    done(g, "movement space")
    ok, msg = verify(g.bb)
    check("black box of that run: chain intact", ok, msg)
    lines = open(g.bb).read().splitlines(keepends=True)
    head = lines[-1].rstrip("\n").split("|")[-1]
    cut = os.path.join(work, "cut.log")
    open(cut, "w").writelines(lines[:-2])
    check("black box cut short: detected with --head", verify(cut)[0] and not verify(cut, head)[0] and verify(g.bb, head)[0])

    print("rules.conf: any mistake rejects the file")
    good = open(os.path.join(ROOT, "rules.conf")).read()
    bad = {
        "a mistyped number in space.deny": good.replace("-1.60  -1.60  0.00", "-1,60  -1.60  0.00"),
        "a mistyped key (space.dney)": good.replace("space.deny ", "space.dney "),
        "no space.allow box": "\n".join(l for l in good.splitlines() if not l.startswith("space.allow")),
        "an unknown rule": good + "\nspeed.max = 9\n",
        "stop distance above warning distance": good.replace("= 0.60", "= 0.10"),
        "negative speed": good.replace("= 2.0 ", "= -2.0 "),
        "speed NaN": good.replace("= 2.0 ", "= nan "),
        "a box with min above max": good.replace("0.80   0.70   1.35", "-0.80   0.70   1.35"),
        "a ninth deny box": good + "".join(f"space.deny d{i} 5 5 5 6 6 6\n" for i in range(8)),
        "a value with trailing junk": good.replace("= 0.02", "= 0.02 0.5"),
        "a line of 400 characters": good + "x" * 400 + "\n",
        "robot.base with two numbers": good.replace("robot.base   0.0  -0.1  0.7", "robot.base 0.0 -0.1"),
        "an empty file": "",
        "binary junk": "".join(chr(random.randrange(1, 255)) for _ in range(3000)),
    }
    for name, text in bad.items():
        path = os.path.join(work, "rules_bad.conf")
        open(path, "w", encoding="latin-1").write(text)
        p = subprocess.run([exe, "--port", str(PORT), "--rules", path, "--blackbox", os.path.join(work, "x.log")],
                           capture_output=True, text=True, errors="replace", timeout=5)
        check(f"{name}: the guard refuses to start", p.returncode == 1 and "rejected" in p.stderr, p.stderr[-200:])
    p = subprocess.run([exe, "--port", str(PORT), "--rules", os.path.join(ROOT, "rules.conf"), "--blackbox", "/nonexistent/dir/bb.log"],
                       capture_output=True, text=True, timeout=5)
    check("black box cannot be opened: the guard refuses to start", p.returncode == 1)


def main():
    work = tempfile.mkdtemp(prefix="blackwing_test_")
    exe = os.path.join(work, "guard")
    subprocess.run(["cc", "-g", "-O1", "-Wall", "-Wextra", "-fsanitize=address,undefined", "-fno-sanitize-recover=undefined",
                    "-o", exe, os.path.join(ROOT, "guard", "guard.c"), "-lm"], check=True)
    tests(exe, work)
    print(f"\n{sum(RESULTS)}/{len(RESULTS)} checks pass")
    sys.exit(0 if all(RESULTS) else 1)


if __name__ == "__main__":
    main()
