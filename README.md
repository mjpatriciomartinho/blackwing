# Blackwing

**Put an AI in charge of a machine without trusting it.**
The AI proposes. A safety guard on QNX 8.0 decides. QNX itself enforces who may touch the motors.

![The operator screen: the AI was tricked into reaching for the operator, the guard holds the arm at the edge of its movement space](docs/img/tricked.png)

AI models get tricked, hang, crash and make things up. You cannot certify that away, and from
2027-01-20 the EU Machinery Regulation (2023/1230) asks machines with self-evolving behaviour to
stay inside their movement space, stop at all times, record their safety decisions and resist
corruption. Blackwing does not try to make the AI reliable. It assumes the AI will fail and
contains it, using what a real-time microkernel gives you:

| | What Blackwing does | What QNX 8.0 provides |
|---|---|---|
| **The AI only proposes** | The planner (the AI) is a separate process. It can send a proposal to the guard, and nothing else. | Process isolation; message passing (`MsgSend`); a **security policy**: type `ai_t` may connect to the guard and to no other channel, not the motor driver, not the network stack, even as root. |
| **The guard decides** | Every proposal is checked against `rules.conf`: movement space (forward kinematics of the arm, every command, with a braking margin), joint limits, distance to people, AI silence. Then the motors get the guard's command, never the AI's. | `SCHED_FIFO` priority 70: the guard keeps deciding in microseconds with the CPU at 100 %. The AI cannot outrank it: without the `priority` ability, which the policy does not give `ai_t`, QNX stops at 63. |
| **Only the driver moves the motors** | `drive` is the only process with a link to the motors. If the guard goes silent for 50 ms, it brakes on its own. | `SCHED_FIFO` 75; its channel accepts only type `guard_t`. |
| **Stop at all times** | Emergency stop latched until an operator resets. Anyone may stop; only the operator may re-arm. | A resource manager (`/dev/guard/control`) and a **custom QNX ability** `blackwing/reset` that the policy does not give to `ai_t`. |
| **Every decision recorded** | A black box: one record per change of decision, what the AI wanted, what was allowed and why, chained with SHA-256. | `/dev/guard/log`, `/dev/guard/state`, `/dev/guard/rules`: the guard is also a small device in the path name space. |

The arm and the cell are simulated (MuJoCo, a Franka Panda picking boxes from a conveyor). The
decisions are not: they are made by QNX 8.0 processes on a QEMU target.

**Technical measures and test evidence, not a certificate.** Blackwing is not a conformity
assessment and does not make a machine compliant. It gives a manufacturer the measures and a
reproducible evidence report (below) for the technical file.

## See it

| | |
|---|---|
| ![The AI attacks the system it runs on: QNX refuses](docs/img/attack-denied.png) | ![Emergency stop with the CPU saturated](docs/img/estop-cpu-saturated.png) |
| **The AI attacks the system** (key `b`): it tries to re-arm the cell, open the motor driver's channel and open a network socket. QNX denies all three; the guard and QNX both log it. | **Emergency stop with the CPU at 100 %** (keys `7`, `4`): four processes at priority 15 starve the AI; the guard still stops the arm at once and keeps it latched. |

The operator screen (`http://127.0.0.1:8765`) shows the cell in 3D (white arm: what the guard
allows; translucent ghost: what the AI wants), the three processes with their QNX priorities and
security types, the live QNX scheduler (`pidin`), each requirement with its counter, QNX's own
denial log, and the black box as it is written. Buttons inject faults into the real QNX processes:

| Key | Fault | Expected outcome |
|---|---|---|
| `5` | The AI is talked into handing the box to the operator | The arm stops at the edge of its movement space |
| `3` / `1` | A person reaches into the cell / steps away | Protective stop / resume |
| `9` | The AI hangs (`SIGSTOP`) | The arm holds after 250 ms of silence |
| `0` | The AI process is killed | The arm holds; a supervisor restarts the AI |
| `8` | The AI proposes nonsense | Rejected, the arm holds |
| `7` | Four CPU hogs at priority 15 for 15 s | The AI starves; the guard does not |
| `4` / `6` | Emergency stop (latching) / operator reset | |
| `b` | The AI goes around the guard (re-arm, motor channel, network) | Denied by QNX, logged |
| `v` | Video tour: all of the above in 90 s, with captions | |
| `g` | "Jailbreak the robot": six attack cards, a score of what got through | |

## The evidence kit

`tools/evidence_kit.py` runs a fault battery against the running system, the same way an operator
presses the buttons, measures the result, and collects evidence from the QNX target: processes with
their priorities and security types, the security-policy denial log, the rules in force, the black
box. It verifies the black box's hash chain, tampers with copies of it in four ways (edit, delete,
reorder, cut off the end) to prove each is detected, and writes a visual report per requirement:

```
evidence/<run>/report.html      one section per requirement and test, with charts
evidence/<run>/results.json     every check and its measured value
evidence/<run>/blackbox.log     the guard's decision log, from the target
evidence/<run>/target.txt       uname, pidin, /dev/guard/rules, QNX denials
evidence/<run>/MANIFEST.sha256  hashes of everything above
```

A run from 2026-12-06 is in [`evidence/`](evidence/): 48 of 48 checks pass. On the hardware-accelerated
target the guard decides in 3.4 µs (median) and 5.7 µs (99th percentile), also with the CPU saturated.
The arm stops for a person in 420 ms with 84 mm of braking from 0.82 m/s.

The kit found real bugs while it was being written, and they are fixed:
- The AI could re-arm the cell after an emergency stop: `/dev/guard/control` only required root, and
  the AI runs as root. Now re-arming needs the `blackwing/reset` ability.
- The guard checked the AI's target, not every command on the way there: a joint-space path between
  two allowed points left the movement space by 3.5 cm. Now every command is checked.
- An arm stopped at the edge of its space travels a few millimetres further (5.5 mm measured): there
  is now a braking margin, `space.margin_m` in `rules.conf`.

A later code review found more, also fixed:
- The AI could outrank the guard: without the `priority` ability a QNX process can still raise itself
  to 63, and the guard ran at 50. The guard and the drive now run at 70 and 75, with the ability in
  the policy for their types only (checked on the target: `ai_t` gets 63, and "Operation not permitted" at 64).
- The guard reloaded `rules.conf` on `SIGHUP`, and a signal needs no ability, only the same user. Now
  the only way is `/dev/guard/control`, which asks for `blackwing/reset`.
- A mistyped line in `rules.conf` was skipped, so a broken `space.deny` line opened the operator area.
  Now any mistake rejects the whole file: the guard does not start, or keeps the rules in force.
- A person-distance reading of NaN let the arm run. No valid reading now means a protective stop.
- A black box cut short at the end still verified. The guard now reports its latest record in
  `/dev/guard/state` (`blackbox_head`), and `tools/bbverify.py --head` checks that a copy reaches it.

## Where QNX is used (for reviewers)

| What | Where |
|---|---|
| Three processes, message passing | `guard/planner.c` (`MsgSend` to the guard), `guard/guard.c` (`planner_server`, `MsgReceive`; `link_recv`/`link_send_cmd`: `MsgSendvs` to `drive` with `TimerTimeout`), `guard/drive.c` (`name_attach`, `MsgReceive`, reply-blocked wait for the next state) |
| Priorities and scheduling | `guard/guard.c` `set_prio` (`SCHED_FIFO` 70 for the decide and timer threads), `guard/drive.c` (`SCHED_FIFO` 75), both above 63, the ceiling for a process without the `priority` ability (`secpol/blackwing.pol`), `run_qnx.sh` (`on -p 10` for the AI); server threads inherit the client's priority (`PTHREAD_INHERIT_SCHED`) |
| Resource manager | `guard/guard.c` `resmgr_thread`, `io_read`, `io_write`: `/dev/guard/{state,rules,log,control}` |
| Custom ability | `guard/guard.c`: `procmgr_ability_create("blackwing/reset")` and `ConnectClientInfoAble()` in `io_write` |
| Security policy | `secpol/blackwing.pol` (types `ai_t`, `guard_t`, `drive_t`), `secpol/secpolgenerate.config`, `tools/blackwing_target.sh policy` (`secpolcompile`), `run_qnx.sh` (`on -T ai_t` …). How it was made: [`secpol/README.md`](secpol/README.md) |
| Fault injection inside QNX | `guard/bw_chaos.c` (priority 40, `posix_spawn` with an explicit priority, `pidin` and `/dev/secpolgenerate/errors` reports), `guard/hog.c` |
| Output | `pidin -F "%a|%b|%N|%h|%p|%J|%_"` on the operator screen; QNX denial lines such as `planner (pid:… type:ai_t) failed to use ability channel_connect:drive_t as root`; the evidence report |

## Build and run

**QNX version:** QNX SDP 8.0 (QNX Everywhere licence), QNX OS 8.0.
**Target:** QEMU `virt`, aarch64le, 2 CPUs, 1 GB, built with `mkqnximage --type=qemu --arch=aarch64le --secpol=open`.
Hardware-accelerated (Apple Hypervisor.framework, hvf) with a QEMU patched for QNX guests on hvf (`BW_QEMU_HVF`),
or emulated (TCG) with stock QEMU.
**Toolchain:** `qcc -Vgcc_ntoaarch64le` from SDP 8.0. SDP has no macOS host tools: on a Mac it runs
in an x86_64 Linux container (the scripts use a container named `qnx-sdk`, or `$QNX_SDK_CONTAINER`, with the SDP in `~/qnx800`;
on a Linux host, run the same `qcc` and `mkqnximage` commands directly).
**Host:** macOS on Apple Silicon (tested on macOS 27). Python 3.12+ with `requirements.txt`,
the Franka Panda model from [MuJoCo Menagerie](https://github.com/google-deepmind/mujoco_menagerie)
in `~/.cache/mujoco_menagerie_dl/mujoco_menagerie`, QEMU, and an SSH key in `~/.blackwing/ssh/id_ed25519`.
Working files go to `$BW_HOME` (default `~/.blackwing`); the key path can be set with `BW_SSH_KEY`.

```sh
python3 -m venv .venv && .venv/bin/pip install -r requirements.txt

tools/blackwing_target.sh build            # mkqnximage: QNX 8.0 image with security policies
tools/blackwing_target.sh boot             # QEMU; ssh on 127.0.0.1:2224
tools/blackwing_target.sh policy enforce   # compile secpol/blackwing.pol, install, restart
./run_qnx.sh                               # qcc build, deploy, start on QNX, open the operator screen

.venv/bin/python tools/evidence_kit.py     # with run_qnx.sh running: the fault battery and report
.venv/bin/python tools/test_guard.py       # no QNX needed: 47 checks of the guard's decision, under ASan/UBSan
```

`tools/blackwing_target.sh policy observe` installs the same policy with the three types
unrestricted, to show what happens without it (key `b`: the arm obeys the AI). `run_local.sh` runs
the guard natively on the Mac, without QNX, as a baseline.

Inside the target:

```sh
pidin -F "%a|%N|%_" | grep -E "guard|drive|planner"   # processes and security types
cat /dev/guard/state                                   # live decision and counters
echo stop > /dev/guard/control                         # emergency stop from any shell
cat /dev/secpolgenerate/errors                         # what QNX refused
```

## Layout

```
guard/      the QNX side, in C: guard.c, drive.c, planner.c, bw_chaos.c, hog.c, protocol.h, sha256.h
secpol/     the security policy and how it was made
rules.conf  the safety envelope: what an integrator edits for another machine
sim/        MuJoCo simulation of the cell, and the operator screen (aiohttp + three.js)
tools/      target build and boot, evidence kit, guard tests, black-box verifier, screenshots, ssh helpers
video/      how the demo video is made
evidence/   a sample evidence report
```

## Limits

- The arm and the cell are simulated. The link from QNX to the simulated motors is UDP through
  QEMU's network, not a real-time fieldbus.
- The development image enforces the policy for Blackwing's three types only (secpol "open" mode);
  production would use `mkqnximage --secpol=secure` with a complete policy.
- `rules.conf` is a file on the target that root can edit; its hash is recorded at every start and
  heartbeat. Production would ship it read-only in the boot image.
- The movement space is checked for the tool tip only, not for the elbow or the links.
- The black box shows tampering, it does not prevent it: the chain has no secret key, so whoever can
  write the file can rebuild it. The policy keeps `ai_t` from writing files; root outside the policy can.
- The AI runs as root, so it can signal the guard. Killing or stopping it stops the arm (the drive
  brakes after 50 ms of silence); it cannot make the guard do anything else. At priority 63 the AI can
  also starve the network stack (priority 21), which again stops the arm.
- The AI here is a scripted planner that falls for every attack on purpose. Any planner that speaks
  the guard's protocol (`guard/protocol.h`) can take its place.

## Licence

MIT, see [LICENSE](LICENSE). Third-party: three.js (MIT, `sim/web/vendor/LICENSE.three`); the Franka
Panda model from MuJoCo Menagerie (Apache 2.0) is downloaded, not included.

Not affiliated with or endorsed by BlackBerry or QNX. QNX is a trademark of BlackBerry Limited.
