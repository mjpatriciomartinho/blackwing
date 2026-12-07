/*
 * Blackwing wire and IPC formats, shared by guard.c and planner.c.
 *
 * Simulator <-> drive: UDP datagrams, little endian, no padding (on the Mac, without
 *                      QNX, the guard talks UDP to the simulator itself).
 * Guard     <-> drive: QNX message passing. drive is the only process that talks to the
 *                      motors; the QNX security policy lets only the guard connect to it.
 * Planner   <-> guard: QNX message passing (MsgSend / MsgReceive / MsgReply).
 */
#ifndef BLACKWING_PROTOCOL_H
#define BLACKWING_PROTOCOL_H
#include <stdint.h>

#define NJ 7
#define STATE_MAGIC 0x42575354u /* "BWST" simulator -> guard */
#define CMD_MAGIC 0x4257434Du   /* "BWCM" guard -> simulator */
#define HELLO_MAGIC 0x42574849u /* "BWHI" guard -> simulator, "I am here" */
#define EVENT_MAGIC 0x42574556u /* "BWEV" guard -> simulator: one black-box record (text follows) */

#define FLAG_SIM_PLANNER 1u /* the simulator brings its own proposal (no QNX planner) */
#define FLAG_BOX_READY 2u   /* a box is waiting at the pickup point */
#define FLAG_ESTOP 4u       /* emergency stop button pressed (latches in the guard) */
#define FLAG_RESET 8u       /* operator reset after an emergency stop */
#define MODE_FOREIGN 0x100u /* cmd_msg.mode bit set by drive: this command did not come from the guard */

typedef struct {
    uint32_t magic, seq;
    double t;              /* sim time, s */
    double q[NJ];          /* measured joint positions, rad */
    double proposal[NJ];   /* simulator-side planner proposal (FLAG_SIM_PLANNER only) */
    double hand_dist;      /* distance person <-> arm, m (safety scanner) */
    double proposal_age;   /* s since the simulator-side planner updated */
    uint32_t flags, pad;
} state_msg;

enum { PLANNER_NONE = 0, PLANNER_OK = 1, PLANNER_GLITCH = 2, PLANNER_STALE = 3 };
enum { EV_NONE = 0, EV_GRASP = 1, EV_RELEASE = 2 };

typedef struct {
    uint32_t magic, seq;
    double cmd[NJ];        /* joint targets the arm will actually follow */
    uint32_t mode, reason;
    double loop_us;        /* guard compute time for this packet */
    double proposal[NJ];   /* what the planner wanted (drawn as the ghost arm) */
    uint32_t gripper;      /* 0..255, from the planner */
    uint32_t event_seq;    /* increments on every planner event */
    uint32_t event_type;   /* EV_* of the latest event */
    uint32_t planner_state;
    double planner_age_ms;    /* since the planner's last message */
    double planner_period_ms; /* planner loop period, measured by the guard */
    double jitter_us;         /* worst lateness of the guard's 2 ms timer, last 100 ms */
    double tip[3];            /* tool tip of the real arm (forward kinematics), m */
    double proposal_tip[3];   /* tool tip the planner wants */
    uint32_t bb_records;      /* black-box records written (EHSR 1.2.1: decision log) */
    uint32_t space_blocks;    /* proposals stopped at the movement-space boundary */
    uint32_t estops;          /* emergency stops honoured */
    uint32_t rejects;         /* nonsense proposals rejected */
} cmd_msg;

_Static_assert(sizeof(state_msg) == 152, "state_msg layout");
_Static_assert(sizeof(cmd_msg) == 240, "cmd_msg layout");

/* QNX message passing between planner and guard */
#define GUARD_NAME "blackwing_guard"
#define PLAN_MSG_TYPE 0x0400 /* above _IO_MAX: our own message type */

typedef struct {
    uint16_t type, subtype;
    uint32_t valid;        /* 0 until the planner has a proposal */
    double proposal[NJ];
    uint32_t gripper, event_seq, event_type, glitch;
    /* the planner's last attempt to bypass the guard (chaos "bypass"), reported honestly so
     * the guard can put the outcome in the black box. errno 0 = the attempt got through. */
    uint32_t bypass_seq;
    int32_t bypass_drive_errno;  /* name_open() of the drive channel */
    int32_t bypass_net_errno;    /* socket() + sendto() of a forged command to the simulator */
    uint32_t bypass_sent;        /* forged commands that were accepted */
    int32_t bypass_ctl_errno;    /* write "reset" to /dev/guard/control (re-arm after an e-stop) */
} plan_msg;

/* QNX message passing between guard and drive (drive is the server) */
#define DRIVE_NAME "blackwing_drive"
#define DRV_STATE 0x0410  /* wait for the next arm state; the reply is a state_msg */
#define DRV_CMD 0x0411    /* a cmd_msg for the motors follows */
#define DRV_EVENT 0x0412  /* one black-box record (text) for the operator screen follows */
typedef struct { uint16_t type, subtype; uint32_t len; } drv_hdr;

typedef struct {           /* the guard's reply: what the planner may know */
    double t;
    double q[NJ];
    uint32_t box_ready, have_state;
} plan_view;

#endif
