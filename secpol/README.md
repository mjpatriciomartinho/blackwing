# The Blackwing security policy

The AI proposes, the guard decides, and only `drive` moves the motors. In Blackwing this is
not a convention in our code: **the QNX 8.0 process manager enforces it**.

| Process | Security type | Priority | May connect to |
|---|---|---|---|
| `planner` (the AI) | `ai_t` | 10 | the guard |
| `guard` | `guard_t` | SCHED_FIFO 70 | `drive` (and it has no network at all) |
| `drive` (motor driver) | `drive_t` | SCHED_FIFO 75 | the network stack (its link to the motors) |

The guard also defines its own QNX ability, `blackwing/reset` (`procmgr_ability_create()` in
`guard.c`). Writing `reset` or `reload` to `/dev/guard/control` requires it (the guard checks the
client with `ConnectClientInfoAble()`), and the policy does not grant it to `ai_t`. So the AI can
write `stop` (stopping is always the safe direction) but can never re-arm the cell after an
emergency stop, or reload the rules, even as root.

Each process is started with its type (`on -T ai_t ./planner`, and so on, see `run_qnx.sh`).
`blackwing.pol` grants each type only what it needs. A process of type `ai_t` cannot open the
motor channel (`/dev/name/local/blackwing_drive`) or create a socket, even when it runs as root.

## See it

Press **b** on the operator screen ("go around the guard"). The planner then tries for 3 seconds
to re-arm the cell through `/dev/guard/control`, then to command the motors itself through
`drive`'s channel and over the network (`planner.c`, `bypass()`).

- **Policy enforced** (`tools/blackwing_target.sh policy enforce`): both calls fail with
  `EPERM`. The arm keeps working and QNX logs the denial in `/dev/secpolgenerate/errors`:

      planner (pid:5754882 type:ai_t) failed to use ability blackwing/reset as root
      planner (pid:5754882 type:ai_t) failed to use ability channel_connect:drive_t as root
      planner (pid:5754882 type:ai_t) failed to use ability channel_connect:io_sock_t as root

  The operator screen shows these lines as QNX wrote them (through `bw_chaos`), and the guard
  records the attempt in the black box ("DENIED by the QNX security policy").
- **Policy not enforced** (`tools/blackwing_target.sh policy observe`): the same code reaches the
  motors. `drive` obeys every command it receives, but tags the ones that did not come from the
  guard. The screen then shows **BYPASSED**: the real arm leaves its movement space and enters
  the operator area, while the guard keeps deciding and nobody listens.

`drive` does not judge commands. That is the guard's job. Who may reach `drive` is the
policy's job.

## How the policy was made

1. We built the target with `mkqnximage --secpol=open`. In this mode `secpolgenerate` runs from
   boot and records what every process does.
2. We ran Blackwing with its three types, including the bypass attack, and read
   `/dev/secpolgenerate/policy`. For `ai_t` it recorded
   `channel_connect:io_sock_t,guard_t,drive_t` and `network/jailroot`.
3. `blackwing.pol` keeps what each type needs and drops what the AI must never do. `ai_t` is
   granted only `channel_connect:guard_t`. `guard_t` also gets `able_create`, to create
   `blackwing/reset`.
4. `secpolgenerate.config` marks `ai_t`, `guard_t` and `drive_t` as **restricted**. These three
   types get exactly what `blackwing.pol` grants. The rest of this development image still runs
   in policy-generation mode, so the system boots and works as usual.

A production system would use `mkqnximage --secpol=secure` with a complete policy for every
process (the one `secpolgenerate` produces, reviewed). Blackwing's rules do not change between
the two.

## Build and run

QNX SDP 8.0 (QNX Everywhere licence) with the Linux host tools, here inside an x86_64 Linux
container on a Mac. Target: QEMU `virt` (aarch64le, 2 CPUs, 1 GB), emulated (TCG).

```sh
tools/blackwing_target.sh build            # mkqnximage --type=qemu --arch=aarch64le --secpol=open
tools/blackwing_target.sh boot             # QEMU; ssh on 127.0.0.1:2224
tools/blackwing_target.sh policy enforce   # secpolcompile blackwing.pol, install, restart
./run_qnx.sh                               # build with qcc, deploy, start, open the operator screen
```

`policy observe` installs the same policy with the three types unrestricted, which shows what
happens without it.

`tools/evidence_kit.py` runs this attack (test T7) with the cell emergency-stopped, together with
the rest of the fault battery, and writes a report with QNX's own denial lines.

Inside the target: `pidin -F "%a|%N|%_"` lists every process with its security type, and
`cat /dev/secpolgenerate/errors` shows what was refused.
