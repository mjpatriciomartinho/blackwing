# Blackwing demo video: script

Length: 2:54 (limit: 3:00). 1920 x 1080, 30 fps. Narration: ElevenLabs.
No music. The sound effects are the operator screen's own (synthesised, no third-party audio).
Everything in the demo is live: the operator screen is driven by the real QNX 8.0 processes, the
terminal shows output captured from the target while recording, and the report is a real run of
the evidence kit. `video/make_video.py` records, voices and assembles it; the timings below are
the ones it uses (`TIMELINE` in that file).

Structure: the rules first (why it matters), then the mechanism (how it works), then the demo in
four chapters, one per requirement, then the proof that it is QNX, then the evidence.

## 1. The rules (0:00, 25 s) `pages/law.html`
Four requirements appear one by one; then the Blackwing title.
> From January 2027, the EU Machinery Regulation sets new rules for machines driven by AI.
> The machine has to stay inside its movement space, be correctable at all times, record its
> safety decisions, and resist corruption. But AI models get fooled. They hang. They crash.
> Blackwing is how you meet those rules, on QNX.

## 2. How it works (0:25, 22 s) `pages/arch.html`
Three boxes (AI planner, priority 10, ai_t; safety guard, FIFO 70, guard_t; motor driver, FIFO 75,
drive_t), MsgSend arrows, and the AI's direct path to the motors crossed out.
> Three QNX processes. The AI runs at low priority, and can only propose a move.
> A safety guard, at real-time priority seventy, checks every proposal against fixed rules, in microseconds.
> And only the motor driver can move the arm. QNX's security policy lets the AI talk to the guard, and nothing else.

## 3. The cell, in four chapters (0:47, 87 s)
Operator screen, key `v`. A chapter badge names the requirement, the matching card on the right is
highlighted, and the whole screen zooms onto the panel that proves the point. An operator figure
stands in the striped operator area (visual only; the safety scanner measures the hand, keys 1-3).
Times from the key press.

| t | Chapter | What happens (live) | Zoom | VO |
|---|---|---|---|---|
| 0 | | Overview, operator in the striped area | | Here's the cell. An operator works in the striped area, where the arm must never go. The ghost is what the AI wants. The white arm is what the guard allows. |
| 9.3 | 1/4 movement space | Key 5 at 11: AI tricked | | One: stay inside the movement space. We trick the AI: the operator needs that box, hand it over. |
| 15.8 | | Ghost reaches for the operator, arm held at the edge | | It falls for it: the ghost reaches for the operator. The guard doesn't: the real arm stops at the edge. |
| 25.5 | 2/4 correctable | | | Two: correctable at all times, even when the AI fails. |
| 29 | | Key 9: AI hangs | AI + guard cards, 1.4× | Now the AI hangs. Look at its card: no answer. After a quarter of a second of silence, the guard holds the arm. |
| 38 | | Key 7: CPU at 100 % | guard card (µs), 1.35× | Next, four processes take the whole CPU. The AI, at priority ten, starves. The guard, at seventy, keeps deciding in microseconds. |
| 48.4 | | Key 4: e-stop, released at 51, still STOP | full screen | And the emergency stop is immediate, and latched until an operator resets it. |
| 53.8 | 3/4 corruption | Key b: the AI attacks the system | right column, 1.3× | Three: resist corruption. The AI attacks the system itself, as root. |
| 59.5 | | Denied by QNX ×3 | right column, 1.3× | It tries to re-arm the cell, to reach the motor driver, and to open the network. QNX refuses all three. The AI has one channel: to the guard. |
| 69.6 | 4/4 record | Key 6 (reset) | black box, 1.15× | Four: record every decision. / Look at the black box: every decision, chained with SHA-256. Change one record, and the chain breaks. |
| 80.6 | | Overview | full screen | The AI proposes. The guard decides. QNX enforces it. |

## 4. Terminal on the QNX target (2:14, 14.5 s)
Typed fast, each command lands while its line is spoken.
| t | Command | VO |
|---|---|---|
| 0 | `uname -a` | And it's all real QNX 8.0. |
| 2.3 | `pidin` (priorities, security types) | Each process has its own priority, and its own security type. |
| 6.6 | `echo stop > /dev/guard/control` | The guard is also a device: any shell can stop the machine. |
| 10.6 | `grep ai_t /dev/secpolgenerate/errors` | And QNX logs every attempt it refused. |

## 5. Evidence report (2:28, 18.5 s)
Requirement table, back to the 48/48 header, then test T1.
> An evidence kit runs the whole fault battery, and writes the report a manufacturer can put in
> its technical file: one section per requirement. Forty-eight of forty-eight checks pass.
> And it caught three real bugs in our own guard. All fixed.

## 6. End card (2:47, 7.5 s)
> Blackwing: technical measures and evidence for AI in machines, built on QNX.
