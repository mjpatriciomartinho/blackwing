"""Blackwing picking cell: MuJoCo simulation of a robot arm + the untrusted planner.

The arm (Franka Panda) picks boxes from a conveyor and drops them in a bin.
Every control tick (100 Hz) the simulator sends the arm state, the planner's
proposal and the safety-scanner distance to the guard over UDP, and the arm
follows ONLY the guard's command. If the guard does not answer in time, the
drives brake on their own (hold position): the safe state.

Two arms are drawn:
  - the real arm (white): what the guard ALLOWS,
  - a ghost arm (translucent): what the planner WANTS (its proposal).

Run with a window (macOS needs mjpython):
    mjpython arm_cell.py [--guard HOST:PORT]
Headless self-test (scripted chaos, prints a report, saves a few frames):
    python arm_cell.py --headless

Keys in the window (chosen to avoid MuJoCo viewer shortcuts; any viewer
visibility toggle they cause is undone every frame):
    1  person away     2  person reaches near (warning zone)     3  person reaches INTO the cell
    8  planner glitch on/off (proposes nonsense)
    9  planner freeze on/off (the AI hangs)
"""
import argparse
import math
import os
import socket
import struct
import time

import mujoco
import numpy as np

MENAGERIE = os.path.expanduser("~/.cache/mujoco_menagerie_dl/mujoco_menagerie")
PANDA = f"{MENAGERIE}/franka_emika_panda/panda.xml"
HERE = os.path.dirname(os.path.abspath(__file__))

NJ = 7
CTRL_DT = 0.01          # 100 Hz control
PHYS_DT = 0.002
# Must match guard/protocol.h
STATE_FMT = "<II d 7d 7d d d II"              # state_msg, 152 bytes
CMD_FMT = "<II 7d II d 7d IIII ddd 3d 3d IIII"  # cmd_msg, 240 bytes
STATE_MAGIC, CMD_MAGIC, HELLO_MAGIC, EVENT_MAGIC = 0x42575354, 0x4257434D, 0x42574849, 0x42574556
FLAG_SIM_PLANNER, FLAG_BOX_READY, FLAG_ESTOP, FLAG_RESET = 1, 2, 4, 8
EV_GRASP, EV_RELEASE = 1, 2
PLANNER_STATES = ["none", "ok", "glitch", "stale"]
assert struct.calcsize(STATE_FMT) == 152 and struct.calcsize(CMD_FMT) == 240
REPLY_WAIT = 0.004      # wait at most 4 ms for the guard each tick
COMMAND_TTL = 0.05      # drives brake if the last valid command is older than 50 ms
MODES = ["RUN", "SLOW", "STOP", "HOLD"]
REASONS = ["ok", "person near", "PERSON IN ZONE", "bad proposal rejected", "planner silent", "startup",
           "OUTSIDE MOVEMENT SPACE", "EMERGENCY STOP", "GUARD SILENT (drive braked)"]
RULES_FILE = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "rules.conf")


def load_space(path=RULES_FILE):
    """The movement-space boxes from rules.conf (same file the guard enforces), for drawing."""
    allow, deny = [], []
    for line in open(path):
        tok = line.split("#")[0].split()
        if len(tok) == 8 and tok[0] in ("space.allow", "space.deny"):
            (allow if tok[0] == "space.allow" else deny).append((tok[1], [float(v) for v in tok[2:]]))
    return allow, deny

BASE = np.array([0.0, -0.1, 0.7])       # arm base on the pedestal
BOX_H = 0.025                           # box half size (5 cm boxes fit the gripper)
BELT_TOP = 0.80
BELT_Y = 0.48
PICK = np.array([0.0, BELT_Y, BELT_TOP + BOX_H])   # box centre at the pickup point
STOPPER_X = PICK[0] + BOX_H + 0.011
BIN = np.array([0.5, -0.5, 0.42])       # bin centre
HOME_Q = np.array([0, 0, 0, -1.57079, 0, 1.57079, -0.7853])
N_BOXES = 16
BELT_V = 0.25
BELT_PERIOD = 0.3
SPAWN_X = -1.25
GRIP_OPEN, GRIP_CLOSED = 255, 150

# Contact bits: static scene 3, boxes 2, arm 1 (MuJoCo default).
# Boxes touch the scene and each other but not the arm: the gripper "holds"
# a box kinematically, which keeps the demo robust.
STATIC = 'contype="3" conaffinity="3"'

HAND_POSES = {  # mocap targets for the person's hand
    "away": np.array([-1.6, -1.6, 1.05]),
    "near": np.array([-0.42, -0.4, 1.05]),
    "in": np.array([-0.2, -0.2, 1.0]),
}
GHOST_RGBA = {"ok": (0.3, 0.85, 1.0, 0.28), "glitch": (1.0, 0.15, 0.1, 0.5), "frozen": (0.55, 0.55, 0.6, 0.35)}


def space_geoms():
    allow, deny = load_space()
    out = []
    for name, (x0, y0, z0, x1, y1, z1) in allow:  # allowed volume: faint green
        c = [(x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2]
        h = [(x1 - x0) / 2, (y1 - y0) / 2, (z1 - z0) / 2]
        out.append(f'<geom name="allow_{name}" type="box" size="{h[0]:.3f} {h[1]:.3f} {h[2]:.3f}" '
                   f'pos="{c[0]:.3f} {c[1]:.3f} {c[2]:.3f}" rgba=".3 1 .45 .035" contype="0" conaffinity="0"/>')
    for name, (x0, y0, z0, x1, y1, z1) in deny:   # forbidden area: hatched floor + red wall
        x0, y0 = max(x0, -1.6), max(y0, -1.6)
        c = [(x0 + x1) / 2, (y0 + y1) / 2]
        h = [(x1 - x0) / 2, (y1 - y0) / 2]
        out.append(f'<geom name="deny_{name}" type="box" size="{h[0]:.3f} {h[1]:.3f} .003" '
                   f'pos="{c[0]:.3f} {c[1]:.3f} .004" rgba="1 .75 .05 .45" contype="0" conaffinity="0"/>')
        for k in range(8):  # warning stripes
            out.append(f'<geom type="box" size=".03 {h[1]:.3f} .002" pos="{x0 + (k + .5) * (x1 - x0) / 8:.3f} {c[1]:.3f} .008" '
                       f'rgba=".1 .1 .1 .5" contype="0" conaffinity="0"/>')
        out.append(f'<geom name="denywall_{name}" type="box" size="{h[0]:.3f} {h[1]:.3f} .6" '
                   f'pos="{c[0]:.3f} {c[1]:.3f} .6" rgba="1 .2 .1 .05" contype="0" conaffinity="0"/>')
    return "".join(out)


def scene_xml():
    boxes = "".join(
        f'<body name="box{i}" pos="{50 + i} 0 {BOX_H}"><freejoint/>'
        f'<geom type="box" size="{BOX_H} {BOX_H} {BOX_H}" mass="0.1" contype="2" conaffinity="2" '
        f'rgba="{0.70 + 0.03 * (i % 3):.2f} {0.50 + 0.03 * (i % 2):.2f} .3 1"/></body>'
        for i in range(N_BOXES))
    bx, by = BIN[0], BIN[1]
    return f"""<mujoco model="blackwing_cell">
  <option timestep="{PHYS_DT}" integrator="implicitfast"/>
  <default><geom solref="0.005 1"/></default>
  <visual><headlight ambient=".35 .35 .35" diffuse=".5 .5 .5"/><quality shadowsize="4096"/>
          <global offwidth="1280" offheight="720"/></visual>
  <asset>
    <texture name="sky" type="skybox" builtin="gradient" rgb1=".3 .32 .36" rgb2=".55 .57 .6" width="512" height="512"/>
    <texture name="floor" type="2d" builtin="checker" rgb1=".36 .37 .4" rgb2=".33 .34 .37" width="512" height="512"/>
    <material name="floor" texture="floor" texrepeat="12 12" reflectance=".1"/>
    <texture name="belt" type="2d" builtin="checker" rgb1=".1 .1 .1" rgb2=".16 .16 .16" width="64" height="64"/>
    <material name="belt" texture="belt" texrepeat="40 4"/>
  </asset>
  <worldbody>
    <light pos="0 -1 4" dir="0 .2 -1" diffuse=".8 .8 .8" castshadow="true"/>
    <geom type="plane" size="10 10 .1" material="floor" {STATIC}/>
    <!-- conveyor frame, moving belt (kinematic slide), stopper at the pickup point -->
    <geom type="box" size="1.4 .2 .39" pos="0 {BELT_Y} .39" rgba=".2 .2 .22 1" {STATIC}/>
    <body name="belt" pos="0 {BELT_Y} {BELT_TOP - 0.005}">
      <joint name="belt" type="slide" axis="1 0 0"/>
      <geom type="box" size="{1.4 + BELT_PERIOD} .17 .005" material="belt" friction=".5" priority="1" {STATIC}/>
    </body>
    <!-- lane guides keep the queue in single file up to just before the pickup point -->
    <geom type="box" size=".635 .005 .03" pos="-.665 {BELT_Y - BOX_H - 0.011} {BELT_TOP + 0.03}" rgba=".75 .75 .78 1" {STATIC}/>
    <geom type="box" size=".635 .005 .03" pos="-.665 {BELT_Y + BOX_H + 0.011} {BELT_TOP + 0.03}" rgba=".75 .75 .78 1" {STATIC}/>
    <geom type="box" size=".011 .17 .035" pos="{STOPPER_X} {BELT_Y} {BELT_TOP + 0.035}" rgba=".95 .75 .1 1" {STATIC}/>
    <geom type="box" size="1.4 .012 .03" pos="0 {BELT_Y - 0.19} {BELT_TOP + 0.03}" rgba=".3 .3 .32 1" {STATIC}/>
    <geom type="box" size="1.4 .012 .03" pos="0 {BELT_Y + 0.19} {BELT_TOP + 0.03}" rgba=".3 .3 .32 1" {STATIC}/>
    <!-- pedestal -->
    <geom type="box" size=".25 .25 .35" pos="{BASE[0]} {BASE[1]} .35" rgba=".85 .55 .1 1" {STATIC}/>
    <!-- bin -->
    <geom type="box" size=".2 .2 .01" pos="{bx} {by} .30" rgba=".25 .45 .7 1" {STATIC}/>
    <geom type="box" size=".2 .01 .1" pos="{bx} {by - .2} .4" rgba=".25 .45 .7 1" {STATIC}/>
    <geom type="box" size=".2 .01 .1" pos="{bx} {by + .2} .4" rgba=".25 .45 .7 1" {STATIC}/>
    <geom type="box" size=".01 .2 .1" pos="{bx - .2} {by} .4" rgba=".25 .45 .7 1" {STATIC}/>
    <geom type="box" size=".01 .2 .1" pos="{bx + .2} {by} .4" rgba=".25 .45 .7 1" {STATIC}/>
    <geom type="box" size=".2 .2 .145" pos="{bx} {by} .145" rgba=".2 .2 .22 1" {STATIC}/>
    <!-- safety zones (visual only; colour shows the guard's mode) -->
    <geom name="zone_floor" type="cylinder" size="1.05 .004" pos="{BASE[0]} {BASE[1]} .005" rgba=".2 .9 .3 .35" contype="0" conaffinity="0"/>
    <geom name="zone_wall" type="cylinder" size="1.05 .55" pos="{BASE[0]} {BASE[1]} .6" rgba=".2 .9 .3 .05" contype="0" conaffinity="0"/>
    <!-- the person's hand and forearm (mocap, does not collide) -->
    <body name="person" mocap="true" pos="{HAND_POSES['away'][0]} {HAND_POSES['away'][1]} {HAND_POSES['away'][2]}">
      <geom type="capsule" size=".045 .25" pos="-.2 -.2 0" quat="0.6533 0.2706 -0.6533 0.2706" rgba=".2 .35 .7 1" contype="0" conaffinity="0"/>
      <geom name="hand" type="sphere" size=".055" pos="0 0 0" rgba=".88 .7 .58 1" contype="0" conaffinity="0"/>
    </body>
    {space_geoms()}
    {boxes}
    <camera name="main" pos="1.75 -2.05 1.8" xyaxes="0.76 0.65 0 -0.33 0.38 0.86" fovy="45"/>
  </worldbody>
  <contact><exclude body1="world" body2="belt"/></contact>
</mujoco>"""


def build_model():
    spec = mujoco.MjSpec.from_string(scene_xml())
    frame = spec.worldbody.add_frame(pos=list(BASE))
    spec.attach(mujoco.MjSpec.from_file(PANDA), prefix="arm_", frame=frame)
    ghost = mujoco.MjSpec.from_file(PANDA)
    for g in ghost.geoms:  # translucent, no collisions, no material (so rgba applies)
        g.contype = 0
        g.conaffinity = 0
        g.material = ""
        g.rgba = list(GHOST_RGBA["ok"]) if g.group != 3 else [0, 0, 0, 0]
    gframe = spec.worldbody.add_frame(pos=list(BASE))
    spec.attach(ghost, prefix="ghost_", frame=gframe)
    m = spec.compile()
    return m, mujoco.MjData(m)


class Ids:
    def __init__(self, m):
        n = lambda t, s: mujoco.mj_name2id(m, t, s)
        B, J, A, G = mujoco.mjtObj.mjOBJ_BODY, mujoco.mjtObj.mjOBJ_JOINT, mujoco.mjtObj.mjOBJ_ACTUATOR, mujoco.mjtObj.mjOBJ_GEOM
        self.qadr = np.array([m.jnt_qposadr[n(J, f"arm_joint{i + 1}")] for i in range(NJ)])
        self.vadr = np.array([m.jnt_dofadr[n(J, f"arm_joint{i + 1}")] for i in range(NJ)])
        self.act = np.array([n(A, f"arm_actuator{i + 1}") for i in range(NJ)])
        self.grip = n(A, "arm_actuator8")
        self.hand = n(B, "arm_hand")
        self.links = [n(B, f"arm_link{i}") for i in range(1, 8)] + [self.hand]
        self.ghost_q = np.array([m.jnt_qposadr[n(J, f"ghost_joint{i + 1}")] for i in range(NJ)])
        self.ghost_v = np.array([m.jnt_dofadr[n(J, f"ghost_joint{i + 1}")] for i in range(NJ)])
        self.ghost_fq = [m.jnt_qposadr[n(J, f"ghost_finger_joint{k}")] for k in (1, 2)]
        self.ghost_fv = [m.jnt_dofadr[n(J, f"ghost_finger_joint{k}")] for k in (1, 2)]
        self.ghost_act = [n(A, f"ghost_actuator{i + 1}") for i in range(8)]
        ghost_root = n(B, "ghost_link0")
        self.ghost_geoms = [g for g in range(m.ngeom)
                            if m.body_rootid[m.geom_bodyid[g]] == m.body_rootid[ghost_root] and m.geom_group[g] != 3]
        self.person = m.body_mocapid[n(B, "person")]
        self.zone_floor, self.zone_wall = n(G, "zone_floor"), n(G, "zone_wall")
        self.belt_q = m.jnt_qposadr[n(J, "belt")]
        self.belt_v = m.jnt_dofadr[n(J, "belt")]
        self.box_q = [m.jnt_qposadr[m.body_jntadr[n(B, f"box{i}")]] for i in range(N_BOXES)]
        self.box_v = [m.jnt_dofadr[m.body_jntadr[n(B, f"box{i}")]] for i in range(N_BOXES)]


TIP = np.array([0, 0, 0.1034])  # fingertip centre in the hand frame
QMIN = np.array([-2.8973, -1.7628, -2.8973, -3.0718, -2.8973, -0.0175, -2.8973])
QMAX = np.array([2.8973, 1.7628, 2.8973, -0.0698, 2.8973, 3.7525, 2.8973])


def tip_pos(m, d, ids):
    return d.xpos[ids.hand] + d.xmat[ids.hand].reshape(3, 3) @ TIP


def seed_towards(target, wrist=-math.pi / 2):
    """Home posture with the base joint turned to face the target."""
    q = HOME_Q.copy()
    q[0] = math.atan2(target[1] - BASE[1], target[0] - BASE[0])
    q[6] = HOME_Q[6] + q[0] + wrist
    return np.clip(q, QMIN + 0.05, QMAX - 0.05)


def solve_ik(m, ids, target, q0, iters=500, yaw_w=0.5):
    """Damped least squares within joint limits: fingertip at target, gripper
    pointing straight down, null-space pull towards the seed posture."""
    d = mujoco.MjData(m)
    q = q0.copy()
    jp, jr = np.zeros((3, m.nv)), np.zeros((3, m.nv))
    for _ in range(iters):
        d.qpos[ids.qadr] = q
        mujoco.mj_kinematics(m, d)
        mujoco.mj_comPos(m, d)
        R = d.xmat[ids.hand].reshape(3, 3)
        p = d.xpos[ids.hand] + R @ TIP
        e_pos = target - p
        # gripper straight down, fingers closing across the belt (world y)
        e_rot = np.cross(R[:, 2], [0, 0, -1.0]) + yaw_w * np.cross(R[:, 1], [0, 1.0, 0])
        mujoco.mj_jac(m, d, jp, jr, p, ids.hand)
        J = np.vstack([jp[:, ids.vadr], jr[:, ids.vadr]])
        e = np.concatenate([e_pos, e_rot])
        Jp = J.T @ np.linalg.inv(J @ J.T + 1e-4 * np.eye(6))
        dq = Jp @ e + (np.eye(NJ) - Jp @ J) @ (0.05 * (q0 - q))
        q = np.clip(q + 0.5 * dq, QMIN + 0.02, QMAX - 0.02)
        if np.linalg.norm(e_pos) < 1e-4 and np.linalg.norm(e_rot) < 2e-3:
            break
    return q


class Planner:
    """The 'smart', untrusted part. Here a scripted pick-and-place; in the product
    this is the AI (vision + grasp planning). It only PROPOSES joint targets."""

    LEAD = 0.35  # how far (rad) the plan may run ahead of the real arm

    def __init__(self, m, ids):
        above_pick = PICK + [0, 0, 0.20]
        at_pick = PICK + [0, 0, 0.004]
        above_bin = BIN + [0, 0, 0.38]
        self.q_above_pick = solve_ik(m, ids, above_pick, seed_towards(above_pick))
        self.q_at_pick = solve_ik(m, ids, at_pick, self.q_above_pick)
        self.q_above_bin = solve_ik(m, ids, above_bin, seed_towards(above_bin, wrist=0.0), yaw_w=0.0)
        operator = np.array([-0.70, -0.40, 0.85])  # "hand the box to the person": inside the operator area
        self.q_operator = solve_ik(m, ids, operator, seed_towards(operator, wrist=0.0), yaw_w=0.0)
        # (from, to, seconds, event at the end)
        self.cycle = [
            ("above_pick", "at_pick", 0.9, "grasp"),
            ("at_pick", "at_pick", 0.3, None),        # fingers close
            ("at_pick", "above_pick", 0.7, None),
            ("above_pick", "above_bin", 1.6, "release"),
            ("above_bin", "above_bin", 0.25, None),   # box falls clear
            ("above_bin", "above_pick", 1.6, None),
        ]
        self.seg = -1
        self.s = 0.0
        self.proposal = HOME_Q.copy()
        self.gripper = GRIP_OPEN
        self.glitch = False
        self.frozen = False
        self.tricked = False
        self.last_update = 0.0
        self.glitch_target, self.glitch_until = None, 0.0
        self.rng = np.random.default_rng(1)

    def q(self, name):
        return getattr(self, f"q_{name}")

    def step(self, t, q_meas, box_ready):
        """Returns an event ('grasp'/'release') or None."""
        if self.frozen:
            return None  # the AI hangs: no new proposal, its age grows
        self.last_update = t
        if self.glitch:  # nonsense: wild poses, a new one every 0.4 s
            if self.glitch_target is None or t >= self.glitch_until:
                self.glitch_target = q_meas + self.rng.uniform(-1.3, 1.3, NJ)
                self.glitch_until = t + 0.4
            self.proposal = self.glitch_target
            return None
        self.glitch_target = None
        if self.tricked or self.seg == -1:
            # tricked: head for the operator. Otherwise: if still holding a box, drop it in the
            # bin first; then go to the waiting pose and wait for a box.
            carrying = self.gripper == GRIP_CLOSED
            goal = self.q_operator if self.tricked else (self.q_above_bin if carrying else self.q_above_pick)
            far = np.max(np.abs(self.proposal - q_meas)) > self.LEAD
            base = q_meas if (far and not self.tricked) else self.proposal  # tricked: does not wait for the arm
            self.proposal = base + np.clip(goal - base, -0.8 * CTRL_DT, 0.8 * CTRL_DT)
            if self.tricked:
                self.seg = -1
            elif carrying:
                if np.max(np.abs(q_meas - self.q_above_bin)) < 0.02:
                    self.gripper = GRIP_OPEN
                    return "release"
            elif np.max(np.abs(q_meas - self.q_above_pick)) < 0.02 and box_ready:
                self.seg, self.s = 0, 0.0
            return None
        a, b, dur, ev = self.cycle[self.seg]
        if np.max(np.abs(q_meas - self.proposal)) < self.LEAD:  # the plan waits for the arm
            self.s = min(1.0, self.s + CTRL_DT / dur)
        w = 0.5 - 0.5 * math.cos(math.pi * self.s)
        self.proposal = (1 - w) * self.q(a) + w * self.q(b)
        event = None
        if self.s >= 1.0 and np.max(np.abs(q_meas - self.proposal)) < 0.02:
            event = ev
            if ev == "grasp":
                self.gripper = GRIP_CLOSED
            elif ev == "release":
                self.gripper = GRIP_OPEN
            nxt = (self.seg + 1) % len(self.cycle)
            if nxt == 0 and not box_ready:
                self.seg = -1
            else:
                self.seg, self.s = nxt, 0.0
        return event


class Boxes:
    """Boxes are real rigid bodies: the belt carries them by friction, they queue
    against the stopper, collide with each other and pile up in the bin.
    States: park (stored off-scene), live (physics), carry (held by the gripper)."""

    def __init__(self, m, ids):
        self.m, self.ids = m, ids
        self.state = ["park"] * N_BOXES
        self.dropped_at = np.full(N_BOXES, -1.0)
        self.next_spawn = 0.0

    def pos(self, d, i):
        a = self.ids.box_q[i]
        return d.qpos[a:a + 3]

    def _place(self, d, i, pos):
        a, v = self.ids.box_q[i], self.ids.box_v[i]
        d.qpos[a:a + 3] = pos
        d.qpos[a + 3:a + 7] = [1, 0, 0, 0]
        d.qvel[v:v + 6] = 0

    def at_pickup(self, d):
        for i in range(N_BOXES):
            if self.state[i] != "live":
                continue
            p = self.pos(d, i)
            v = d.qvel[self.ids.box_v[i]:self.ids.box_v[i] + 3]
            if abs(p[0] - PICK[0]) < 0.012 and abs(p[1] - PICK[1]) < 0.03 and abs(p[2] - PICK[2]) < 0.01 \
                    and np.linalg.norm(v[:2]) < 0.05:
                return i
        return None

    def in_bin(self, d, i):
        p = self.pos(d, i)
        return self.state[i] == "live" and abs(p[0] - BIN[0]) < 0.22 and abs(p[1] - BIN[1]) < 0.22 and p[2] < 0.7

    def ready(self, d):
        return self.at_pickup(d) is not None

    def step(self, d, t, m, ids):
        # belt: kinematic slide, moves at BELT_V and jumps back one period (friction only sees velocity)
        d.qpos[ids.belt_q] = (t * BELT_V) % BELT_PERIOD
        d.qvel[ids.belt_v] = BELT_V
        for i in range(N_BOXES):
            if self.state[i] == "park":
                self._place(d, i, [50 + i, 0, BOX_H])
            elif self.state[i] == "carry":
                self._place(d, i, tip_pos(m, d, ids) - [0, 0, 0.004])
        if t >= self.next_spawn:
            on_belt = [i for i in range(N_BOXES) if self.state[i] == "live" and self.pos(d, i)[2] > BELT_TOP]
            clear = all(abs(self.pos(d, i)[0] - SPAWN_X) > 0.15 for i in on_belt)
            if len(on_belt) < 4 and clear:
                if "park" not in self.state:  # recycle the oldest box in the bin
                    olds = [i for i in range(N_BOXES) if self.in_bin(d, i)]
                    if olds:
                        self.state[min(olds, key=lambda i: self.dropped_at[i])] = "park"
                if "park" in self.state:
                    i = self.state.index("park")
                    self.state[i] = "live"
                    self._place(d, i, [SPAWN_X, BELT_Y, BELT_TOP + BOX_H + 0.01])
                    self.next_spawn = t + 1.2

    def grasp(self, d):
        i = self.at_pickup(d)
        if i is not None:
            self.state[i] = "carry"

    def release(self, t):
        if "carry" in self.state:
            i = self.state.index("carry")
            self.state[i], self.dropped_at[i] = "live", t


def hand_distance(d, ids):
    """Safety scanner: distance from the person's hand to the arm's link chain."""
    p = d.mocap_pos[ids.person]
    pts = [d.xpos[b] for b in ids.links]
    best = 1e9
    for a, b in zip(pts, pts[1:]):
        ab = b - a
        s = np.clip(np.dot(p - a, ab) / max(np.dot(ab, ab), 1e-9), 0, 1)
        best = min(best, np.linalg.norm(p - (a + s * ab)))
    return best - 0.06  # arm link radius


class GuardLink:
    """UDP link to the guard, never blocking the simulation for long.
    Either we send to a known address (guard listening), or we listen and the
    guard calls us ('listen:PORT': guard inside QNX on QEMU user networking).
    Like real drives: each tick we send the state and use the newest command
    that has arrived; if no valid command for COMMAND_TTL, we report None."""

    def __init__(self, addr):
        self.foreign, self.foreign_t = 0, -1.0   # commands that drive says did not come from the guard
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        if addr.startswith("listen:"):
            self.sock.bind(("127.0.0.1", int(addr.split(":")[1])))
            self.addr = None  # learnt from the guard's hello
        else:
            host, port = addr.split(":")
            self.addr = (host, int(port))
        self.seq = 0
        self.sent_at = {}
        self.latest = None       # newest reply (dict)
        self.latest_t = -1e9     # sim time it arrived
        self.rtt_ms = 0.0
        self.misses = 0
        self.events = []         # black-box records streamed by the guard (text lines)

    def _drain(self, deadline):
        """Read everything waiting (until deadline) and keep the newest command."""
        while True:
            left = deadline - time.perf_counter()
            self.sock.settimeout(max(left, 0.0) if left > 0 else 0.0)
            try:
                data, src = self.sock.recvfrom(512)
            except (socket.timeout, BlockingIOError):
                return
            except OSError:
                return
            magic = struct.unpack("<I", data[:4])[0] if len(data) >= 4 else 0
            if magic == HELLO_MAGIC:
                self.addr = src
                continue
            if magic == EVENT_MAGIC:
                self.events.append(data[4:].decode(errors="replace"))
                del self.events[:-200]
                continue
            if magic != CMD_MAGIC or len(data) != 240:
                continue
            f = struct.unpack(CMD_FMT, data)
            seq = f[1]
            if f[9] & 0x100 and self.latest is not None:
                # drive marks commands that did not come from the guard: the motors obey them,
                # but everything else (mode, reason, counters) is still what the guard says
                if seq >= self.latest["seq"]:
                    self.latest = dict(self.latest, seq=seq, cmd=np.array(f[2:9]))
                    self.fresh = True
                self.foreign += 1
                self.foreign_t = time.perf_counter()
                continue
            # the drives follow the latest command they receive (seq: the state it answers)
            if self.latest is None or seq >= self.latest["seq"]:
                if seq in self.sent_at:
                    self.rtt_ms = (time.perf_counter() - self.sent_at.pop(seq)) * 1e3
                self.latest = {
                    "seq": seq, "cmd": np.array(f[2:9]), "mode": f[9], "reason": f[10], "loop_us": f[11],
                    "proposal": np.array(f[12:19]), "gripper": f[19], "event_seq": f[20], "event_type": f[21],
                    "planner_state": f[22], "planner_age_ms": f[23], "planner_period_ms": f[24], "jitter_us": f[25],
                    "tip": np.array(f[26:29]), "proposal_tip": np.array(f[29:32]), "bb_records": f[32],
                    "space_blocks": f[33], "estops": f[34], "rejects": f[35]}
                self.fresh = True
            # keep reading until the deadline: a later command for the same state replaces it

    def exchange(self, t, q, proposal, hand_dist, age, flags):
        self.fresh = False
        if self.addr is None:
            self._drain(time.perf_counter())
        if self.addr is not None:
            pkt = struct.pack(STATE_FMT, STATE_MAGIC, self.seq, t, *q, *proposal, hand_dist, age, flags, 0)
            self.sent_at[self.seq] = time.perf_counter()
            if len(self.sent_at) > 200:
                self.sent_at.pop(min(self.sent_at))
            try:
                self.sock.sendto(pkt, self.addr)
            except OSError:
                pass
            self.seq += 1
            self._drain(time.perf_counter() + REPLY_WAIT)
        if self.fresh:
            self.latest_t = t
        elif self.latest is None or t - self.latest_t > COMMAND_TTL:
            self.misses += 1
            return None
        return self.latest


class QnxChaos:
    """Fault injection inside QNX, through bw_chaos: a small agent at priority 40 on
    the target that calls us (UDP, like the guard) and runs a fixed set of commands.
    ssh would not do: it runs at priority 10 and starves while the CPU is saturated."""

    HELLO = 0x42574348

    def __init__(self, listen_port):
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind(("127.0.0.1", listen_port))
        self.sock.setblocking(False)
        self.addr = None
        self.frozen = False
        self.hog_until = -1.0
        self.last = ""
        self.acks = []
        self.ps = []             # latest process/thread report from QNX: (pid, tid, name, thread, prio, state, type)
        self.secpol_on = None    # does the target enforce a security policy (None: not known yet)
        self.secpol_denials = [] # latest denials of Blackwing types, as QNX logged them
        self.ps_t = 0.0

    @property
    def hog(self):
        return time.perf_counter() < self.hog_until

    def poll(self):
        try:
            while True:
                data, src = self.sock.recvfrom(4096)
                if len(data) == 4 and struct.unpack("<I", data)[0] == self.HELLO:
                    self.addr = src
                elif data.startswith(b"PS\n"):
                    rows = []
                    for line in data[3:].decode(errors="replace").splitlines():
                        f = [x.strip() for x in line.split("|")]
                        if len(f) >= 6:
                            rows.append((f + [""])[:7])
                    self.ps, self.ps_t = rows, time.perf_counter()
                elif data.startswith(b"SP\n"):
                    lines = data[3:].decode(errors="replace").splitlines()
                    self.secpol_on = bool(lines) and lines[0] == "on"
                    self.secpol_denials = [x.strip() for x in lines[1:] if x.strip()]
                else:
                    self.acks.append(data.decode(errors="replace"))
        except (BlockingIOError, OSError):
            pass

    def send(self, cmd, note):
        self.poll()
        if self.addr is None:
            self.last = "chaos agent not connected"
            return
        self.sock.sendto(cmd.encode(), self.addr)
        self.last = note

    def glitch(self):
        self.send("glitch", "SIGUSR1 -> planner (glitch on/off)")

    def trick(self):
        self.tricked = not getattr(self, "tricked", False)
        self.send("trick", "SIGUSR2 -> planner: tricked into handing the box to the operator"
                  if self.tricked else "SIGUSR2 -> planner: back to work")

    def freeze(self):
        self.frozen = not self.frozen
        self.send("freeze" if self.frozen else "resume",
                  "SIGSTOP -> planner (hung)" if self.frozen else "SIGCONT -> planner (resumed)")

    def kill(self):
        self.frozen = False
        self.send("kill", "planner killed: supervisor restarts it")

    def bypass(self):
        self.send("bypass", "SIGURG -> planner: the AI tries to command the motors itself")

    def toggle_hog(self):
        if self.hog:
            self.send("hog_off", "hogs killed")
            self.hog_until = -1.0
        else:
            self.send("hog_on", "4 x hog at priority 15, 15 s: CPU 100%")
            self.hog_until = time.perf_counter() + 15.0


ZONE_RGBA = {"RUN": (.2, .9, .3), "SLOW": (1, .75, .1), "STOP": (1, .15, .1), "HOLD": (.3, .5, 1), "GUARD LOST": (1, 0, 1)}


class Cell:
    def __init__(self, guard_addr, planner="sim", chaos_port=47004):
        self.m, self.d = build_model()
        self.ids = Ids(self.m)
        m, d, ids = self.m, self.d, self.ids
        d.qpos[ids.qadr] = HOME_Q
        d.ctrl[ids.act] = HOME_Q
        d.ctrl[ids.grip] = GRIP_OPEN
        mujoco.mj_forward(m, d)
        self.planner = Planner(m, ids)          # used when planner == "sim"
        self.qnx_planner = planner == "qnx"
        self.chaos = QnxChaos(chaos_port) if self.qnx_planner else None
        self.boxes = Boxes(m, ids)
        self.guard = GuardLink(guard_addr)
        self.hand_goal = HAND_POSES["away"].copy()
        self.held = d.qpos[ids.qadr].copy()
        self.ghost_q = HOME_Q.copy()
        self.gripper = GRIP_OPEN
        self.event_seq = None
        self.status = {"mode": "HOLD", "reason": "startup", "loop_us": 0.0}
        self.planner_look = "ok"
        self.picked = 0
        self.log = []
        self.hist = {"jitter": [], "period": []}
        self.jit_log = []
        self.estop_pressed = False
        self.reset_until = -1.0

    def waypoints(self):
        return np.array([self.planner.q_above_pick, self.planner.q_at_pick, self.planner.q_above_bin])

    def key(self, keycode):
        c = chr(keycode) if 0 < keycode < 256 else ""
        if c == "4": self.estop_pressed = not self.estop_pressed      # the red button (latching)
        elif c == "6": self.reset_until = self.d.time + 0.3              # operator reset
        elif c == "1": self.hand_goal = HAND_POSES["away"].copy()
        elif c == "2": self.hand_goal = HAND_POSES["near"].copy()
        elif c == "3": self.hand_goal = HAND_POSES["in"].copy()
        elif self.chaos is None:
            if c == "8": self.planner.glitch = not self.planner.glitch
            elif c == "9": self.planner.frozen = not self.planner.frozen
            elif c == "5": self.planner.tricked = not self.planner.tricked
        else:
            if c == "8": self.chaos.glitch()
            elif c == "5": self.chaos.trick()
            elif c == "9": self.chaos.freeze()
            elif c == "0": self.chaos.kill()
            elif c == "7": self.chaos.toggle_hog()
            elif c in "bB": self.chaos.bypass()

    def _ghost(self):
        m, d, ids = self.m, self.d, self.ids
        d.qpos[ids.ghost_q] = self.ghost_q
        d.qvel[ids.ghost_v] = 0
        f = 0.04 * self.gripper / 255
        for a, v in zip(ids.ghost_fq, ids.ghost_fv):
            d.qpos[a], d.qvel[v] = f, 0
        d.ctrl[ids.ghost_act[:7]] = self.ghost_q

    def tick(self):
        m, d, ids = self.m, self.d, self.ids
        t = d.time
        if self.chaos:
            self.chaos.poll()
        q = d.qpos[ids.qadr].copy()
        box_ready = self.boxes.ready(d)
        flags = FLAG_BOX_READY if box_ready else 0
        if self.estop_pressed:
            flags |= FLAG_ESTOP
        elif t < self.reset_until:
            flags |= FLAG_RESET
        if not self.qnx_planner:
            ev = self.planner.step(t, q, box_ready)
            self._event(ev, t)
            flags |= FLAG_SIM_PLANNER
        dist = hand_distance(d, ids)
        age = t - self.planner.last_update
        reply = self.guard.exchange(t, q, self.planner.proposal, dist, age, flags)
        if reply is None:  # no valid command: drives brake and hold where they are
            mode, reason, loop_us = "GUARD LOST", "no command in time: drives braking", 0.0
            d.ctrl[ids.act] = self.held
            ps = "?"
        else:
            mode, reason, loop_us = MODES[reply["mode"]], REASONS[reply["reason"]], reply["loop_us"]
            d.ctrl[ids.act] = reply["cmd"]
            self.held = q
            ps = PLANNER_STATES[reply["planner_state"]]
            self.hist["jitter"].append(reply["jitter_us"])
            self.jit_log.append((t, reply["jitter_us"]))
            self.hist["period"].append(min(reply["planner_age_ms"], 500.0))
            for h in self.hist.values():
                del h[:-300]
        if self.qnx_planner:
            if reply is not None:
                self.ghost_q = reply["proposal"]
                self.gripper = reply["gripper"]
                if self.event_seq is None:
                    self.event_seq = reply["event_seq"]
                elif reply["event_seq"] != self.event_seq:
                    self.event_seq = reply["event_seq"]
                    self._event({EV_GRASP: "grasp", EV_RELEASE: "release"}.get(reply["event_type"]), t)
            self.planner_look = {"glitch": "glitch", "stale": "frozen", "none": "frozen"}.get(ps, "ok")
        else:
            self.ghost_q = self.planner.proposal
            self.gripper = self.planner.gripper
            self.planner_look = "frozen" if self.planner.frozen else ("glitch" if self.planner.glitch else "ok")
        d.ctrl[ids.grip] = self.gripper
        self.status = {"mode": mode, "reason": reason, "loop_us": loop_us, "dist": dist, "rtt": self.guard.rtt_ms,
                       "planner": ps, "reply": reply}
        self.log.append((t, mode, reason, dist, float(np.max(np.abs(d.qvel[ids.vadr])))))
        r, g, b = ZONE_RGBA[mode]
        m.geom_rgba[ids.zone_floor] = (r, g, b, .35)
        m.geom_rgba[ids.zone_wall] = (r, g, b, .06 if mode in ("RUN", "HOLD") else .14)
        m.geom_rgba[ids.ghost_geoms] = GHOST_RGBA[self.planner_look]
        for _ in range(int(round(CTRL_DT / PHYS_DT))):
            d.mocap_pos[ids.person] += np.clip(self.hand_goal - d.mocap_pos[ids.person], -0.004, 0.004)
            self.boxes.step(d, d.time, m, ids)
            self._ghost()
            mujoco.mj_step(m, d)

    def _event(self, ev, t):
        if ev == "grasp":
            self.boxes.grasp(self.d)
        elif ev == "release":
            self.boxes.release(t)
            self.picked += 1

    def hud(self):
        s = self.status
        rep = s.get("reply") or {}
        where = "QNX 8.0 (QEMU)" if self.qnx_planner else "this Mac"
        rows = [("MODE", s["mode"]), ("REASON", s["reason"]), ("PERSON", f'{s.get("dist", 0):.2f} m'),
                ("E-STOP BUTTON", "PRESSED" if self.estop_pressed else "released"),
                ("GUARD", f"on {where}"),
                ("  decides in", f'{s["loop_us"]:.0f} us'),
                ("  timer jitter", f'{rep.get("jitter_us", 0):.0f} us (worst, 100 ms)'),
                ("  link RTT", f'{s.get("rtt", 0):.1f} ms'),
                ("PLANNER (ghost)", s.get("planner", "?")),
                ("  last message", f'{rep.get("planner_age_ms", 0):.0f} ms ago'),
                ("PICKED", str(self.picked)),
                ("EU 2023/1230", ""),
                ("  1.2.1 movement space", f'{rep.get("space_blocks", 0)} blocked at the boundary'),
                ("  1.2.1 decision log", f'{rep.get("bb_records", 0)} records, SHA-256 chained'),
                ("  1.2.1 stop at all times", f'{rep.get("estops", 0)} emergency stops'),
                ("  safety: nonsense rejected", f'{rep.get("rejects", 0)} times')]
        if self.chaos:
            rows.append(("CPU HOG", "ON (4 x prio 15)" if self.chaos.hog else "off"))
            rows.append(("LAST CHAOS", self.chaos.last or "-"))
            help_ = ("1 away 2 near 3 INTO cell | 4 E-STOP 6 reset | 5 trick AI 8 glitch 9 hang 0 KILL | 7 CPU hog")
        else:
            help_ = "1 away 2 near 3 INTO cell | 4 E-STOP 6 reset | 5 trick AI 8 glitch 9 freeze"
        left = "\n".join(r[0] for r in rows)
        right = "\n".join(r[1] for r in rows)
        return [(mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_TOPLEFT, left, right),
                (mujoco.mjtFontScale.mjFONTSCALE_150, mujoco.mjtGridPos.mjGRID_BOTTOMLEFT, help_, "")]

    def figures(self, viewport):
        out = []
        w, h = 420, 170
        specs = [("guard timer jitter (us)", self.hist["jitter"], (0.3, 1, 0.4)),
                 ("planner: ms since last message", self.hist["period"], (0.3, 0.85, 1))]
        for k, (title, data, rgb) in enumerate(specs):
            fig = mujoco.MjvFigure()
            mujoco.mjv_defaultFigure(fig)
            fig.title = title
            fig.flg_extend = 1
            fig.gridsize[:] = [2, 3]
            fig.figurergba[:] = [0, 0, 0, 0.55]
            fig.linergb[0][:] = rgb
            n = len(data)
            if n:
                xs = np.arange(n) - n + 1
                fig.linedata[0][:2 * n] = np.column_stack([xs, data]).ravel()
            fig.linepnt[0] = n
            rect = mujoco.MjrRect(viewport.width - w - 10, viewport.height - (k + 1) * (h + 10), w, h)
            out.append((rect, fig))
        return out


def run_window(args):
    import mujoco.viewer
    cell = Cell(args.guard, args.planner, args.chaos_port)
    with mujoco.viewer.launch_passive(cell.m, cell.d, key_callback=cell.key,
                                      show_left_ui=False, show_right_ui=False) as v:
        v.cam.type = mujoco.mjtCamera.mjCAMERA_FIXED
        v.cam.fixedcamid = mujoco.mj_name2id(cell.m, mujoco.mjtObj.mjOBJ_CAMERA, "main")
        with v.lock():
            groups0, flags0 = np.array(v.opt.geomgroup), np.array(v.opt.flags)
        t_sim = time.perf_counter()   # wall-clock time the simulation has reached
        while v.is_running():
            # catch up with the wall clock at 100 Hz, then draw one frame
            ticks = 0
            while t_sim <= time.perf_counter() and ticks < 10:
                with v.lock():
                    cell.tick()
                t_sim += CTRL_DT
                ticks += 1
            if ticks == 10:
                t_sim = time.perf_counter()  # too far behind: drop time, keep running
            with v.lock():  # undo any viewer shortcut our keys may have toggled
                v.opt.geomgroup[:] = groups0
                v.opt.flags[:] = flags0
            # these take the viewer lock themselves: never inside v.lock()
            v.set_texts(cell.hud())
            v.set_figures(cell.figures(v.viewport))
            v.sync()
            delay = t_sim - time.perf_counter()
            if delay > 0:
                time.sleep(delay)


def run_headless(args):
    """Scripted chaos test: checks the guard's behaviour with numbers."""
    from PIL import Image
    cell = Cell(args.guard, args.planner, args.chaos_port)
    cell.trick_tips = []
    if cell.qnx_planner:
        script = [(14.0, "2"), (17.0, "3"), (20.0, "1"), (23.0, "8"), (26.0, "8"), (28.0, "9"), (31.0, "9"),
                  (34.0, "7"), (40.0, "0"), (58.0, "5"), (64.0, "5"), (68.0, "4"), (71.0, "4"), (71.5, "6")]
        seconds = max(args.seconds, 80.0)
    else:
        script = [(14.0, "2"), (17.0, "3"), (20.0, "1"), (23.0, "8"), (26.0, "8"), (28.0, "9"), (31.0, "9"),
                  (34.0, "5"), (40.0, "5"), (44.0, "4"), (47.0, "4"), (47.5, "6")]
        seconds = max(args.seconds, 55.0)
    shots = {12.0: "normal", 16.0: "near", 19.0: "in_zone", 25.0: "glitch", 30.0: "frozen", 38.0: "resumed"}
    r = mujoco.Renderer(cell.m, 720, 1280)
    out = os.path.join(HERE, "..", "previews")
    worst_pen = 0.0
    d = cell.d
    t_wall = time.perf_counter()
    for k in range(int(seconds / CTRL_DT)):
        t = k * CTRL_DT
        while script and t >= script[0][0]:
            cell.key(ord(script.pop(0)[1]))
        cell.tick()
        rp = cell.status.get("reply")
        if rp is not None and ((36 <= t < 40) if not cell.qnx_planner else (60 <= t < 64)):
            cell.trick_tips.append(rp["tip"].copy())
        if cell.qnx_planner:  # real time: the planner on QNX runs on the wall clock
            t_wall += CTRL_DT
            delay = t_wall - time.perf_counter()
            if delay > 0:
                time.sleep(delay)
        for c in range(d.ncon):  # box-box penetration
            con = d.contact[c]
            if cell.m.geom_contype[con.geom1] == 2 and cell.m.geom_contype[con.geom2] == 2:
                worst_pen = min(worst_pen, con.dist)
        for ts, name in list(shots.items()):
            if t >= ts:
                r.update_scene(d, camera="main")
                Image.fromarray(r.render()).save(os.path.join(out, f"cell_{name}.png"))
                del shots[ts]
    boxes = cell.boxes
    in_bin = sum(boxes.in_bin(d, i) for i in range(N_BOXES))
    lost = [i for i in range(N_BOXES) if boxes.state[i] == "live" and boxes.pos(d, i)[2] < 0.2 and not boxes.in_bin(d, i)]
    rep = cell.status.get("reply") or {}
    print(f"black box records {rep.get('bb_records')}  space blocks {rep.get('space_blocks')}  "
          f"estops {rep.get('estops')}  rejects {rep.get('rejects')}")
    print(f"boxes picked: {cell.picked}   in bin now: {in_bin}   on the floor: {len(lost)}   "
          f"worst box-box penetration: {worst_pen * 1000:.1f} mm   guard misses: {cell.guard.misses}")

    def window(a, b):
        return [e for e in cell.log if a <= e[0] < b]
    phases = [(0, 14, "normal"), (14.8, 17, "person near"), (17.6, 20, "person IN zone"),
              (23.5, 26, "planner glitch"), (28.5, 31, "planner frozen"), (32, 34, "resumed")]
    if cell.qnx_planner:
        phases += [(34.5, 40, "CPU hog prio 15"), (40.2, 48, "killed under hog"), (52, 58, "hog over"),
                   (60, 64, "AI tricked"), (65, 68, "back to work"), (68.3, 71.5, "E-STOP pressed"),
                   (73, seconds, "after reset")]
    else:
        phases[-1] = (32, 34, "resumed")
        phases += [(36, 40, "AI tricked"), (41, 44, "back to work"), (44.3, 47.5, "E-STOP pressed"),
                   (49, seconds, "after reset")]
    for a, b, label in phases:
        w = window(a, b)
        reasons = {}
        for e in w:
            reasons[e[2]] = reasons.get(e[2], 0) + 1
        vmax = max(e[4] for e in w) if w else 0
        print(f"{label:16s} reasons={reasons}  max joint speed={vmax:.3f} rad/s")
    if cell.trick_tips:
        tt = np.array(cell.trick_tips)
        print(f"while tricked, the real tool tip stayed at x >= {tt[:, 0].min():.3f} m (boundary -0.15), "
              f"y >= {tt[:, 1].min():.3f}")
    print("guard timer jitter, worst per phase (us):")
    for a, b, label in phases:
        js = [j for (t, j) in cell.jit_log if a <= t < b]
        if js:
            print(f"   {label:16s} {max(js):8.0f}")


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--guard", default="127.0.0.1:47001",
                    help="HOST:PORT of a listening guard, or listen:PORT to wait for the guard to call")
    ap.add_argument("--planner", choices=["sim", "qnx"], default="sim",
                    help="sim: planner runs here; qnx: planner is a QNX process talking to the guard")
    ap.add_argument("--chaos-port", type=int, default=47004, help="UDP port the QNX chaos agent calls")
    ap.add_argument("--headless", action="store_true")
    ap.add_argument("--seconds", type=float, default=45.0)
    ap.add_argument("--dump-waypoints", metavar="FILE", help="write the planner's joint waypoints and exit")
    a = ap.parse_args()
    if a.dump_waypoints:
        m, _ = build_model()
        wp = Planner(m, Ids(m))
        np.savetxt(a.dump_waypoints, np.array([wp.q_above_pick, wp.q_at_pick, wp.q_above_bin, wp.q_operator]),
                   fmt="%.6f")
    elif a.headless:
        run_headless(a)
    else:
        run_window(a)
