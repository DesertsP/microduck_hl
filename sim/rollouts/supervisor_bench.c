/* Offline MuJoCo simulation harness only (never compiled into robotd).
 *
 * Textually appended after frozen policies/fusion_v1/walk.c.gz and
 * policies/supervisor/{rise_damping.c,command_supervisor.c} to benchmark all
 * 4 control stacks (ONNX, Q12, frozen task_r, m02/m03 command supervisor) in
 * lockstep within one translation unit.
 *
 * Compile-time switches:
 *   - MD_FIELD_HANDOFF_RESET=1     Clear controller and session after RECOVERED
 *                                  (mirrors field_handoff in m02/m03 damping trials).
 *   - MD_RUNTIME_DAMPING_TOGGLE=1  Enable actor 4 (m03) predictive rise damping.
 */
#include "supervisor/abi.h"
#include "supervisor/command_session.h"
#include "supervisor/fusion_state.h"

static struct {
    ManualSession ctx;
    int actor;
    int t;
    int slot;
    double *events;
    double *log;
    WalkFn walk;
    WalkFn nnseat;
    SeatStep seat;
    Transfer transfer;
    TaskFn frozen;
} b;

API void setup(int actor, double *events, double *log, WalkFn walk, WalkFn nnseat,
               SeatStep seat, Transfer transfer, TaskFn frozen) {
    memset(&b, 0, sizeof(b));
#if defined(MD_RUNTIME_DAMPING_TOGGLE) && MD_RUNTIME_DAMPING_TOGGLE
    md_damping_enabled = (actor == 4);
#endif
    b.actor = actor;
    b.events = events;
    b.log = log;
    b.walk = walk;
    b.nnseat = nnseat;
    b.seat = seat;
    b.transfer = transfer;
    b.frozen = frozen;
}

API int gate_only(Manual *m, const Pad *a, int inhibit) {
    return pad_tick(m, a, inhibit);
}

API int trial(const double *p, double *s, const double *obs, double *u) {
    int t = b.t++;
    double *e = b.events + 12 * t;
    double *l = b.log + 10 * t;
    Pad a = {MD_CONTROL_DT_MS * (t + 1),
             (long long)e[0],
             (long long)e[1],
             (int)e[2],
             (int)e[3],
             (int)e[4],
             (int)e[5],
             {e[6], e[7], e[8]}};
    int flags = (int)e[9];
    int press = (int)e[10];
    int rc = 0;
    double o[MD_OBS_DIM];
    memcpy(o, obs, sizeof(o));
    ManualSession *c = &b.ctx;
    if (b.actor >= 3) {
#if defined(MD_FIELD_HANDOFF_RESET) && MD_FIELD_HANDOFF_RESET
        /* Mirror field_handoff: clear controller and session after RECOVERED.
         * The engine retains the last delivered actions.
         */
        if (s[MD_S_RISE_FLOW_DONE]) {
            memset(s, 0, MD_STATE_DIM * sizeof(double));
            memset(c, 0, sizeof(*c));
        }
#endif
        rc = manual_step(c, p, s, o, u, &a, flags, press, (int)e[11], b.seat, b.transfer);
        b.slot = c->sitting;
    } else if (b.actor == 2) {
        /* Original task_r receives the actual sample number, even on repeats. */
        if (press) {
            b.slot = 1;
        }
        if (b.slot && c->seat[MD_SEAT_DONE]) {
            if (!b.transfer(c->seat, s)) {
                return FAULT_NO_WRITE;
            }
            s[MD_S_HANDOFF_ACTIVE] = 1.;
            memcpy(s + MD_S_HANDOFF_PREV_ACT, o + MD_OBS_PREV_ACT_BASE,
                   MD_ACT_DIM * sizeof(double));
            s[MD_S_HANDOFF_BLEND_A] = s[MD_S_HANDOFF_BLEND_B] = 0.;
            b.slot = 0;
        }
        if (b.slot) {
            rc = b.seat(p, c->seat, o, u, flags | MD_FLAG_ACTION_ARM, 1);
        } else {
            int bits = MANUAL_R | PATH_R | OPEN_R;
            if (a.authorized && a.now_ms - a.sent_ms < MD_CMD_LEASE_MS) {
                bits |= CURRENT_R | VALID_R;
            }
            if (a.stop) {
                bits |= STOP_R;
            }
            if (a.emergency) {
                bits |= TAKEOVER_R;
            }
            memcpy(o + MD_OBS_CMD_VX, a.twist, sizeof(a.twist));
            rc = b.frozen(p, s, o, u, flags, bits, a.owner, (int)a.seq);
        }
    } else {
        /* Common transport for the two legacy velocity-only interfaces. */
        if (press) {
            b.slot = 1;
        }
        if (b.slot > 350) {
            b.slot = 0;
        }
        if (pad_tick(&c->pad, &a, b.slot != 0)) {
            return FAULT_NO_WRITE;
        }
        memcpy(o + MD_OBS_CMD_VX, c->pad.target, sizeof(c->pad.target));
        if (!b.slot && b.actor == 1) {
            rc = ((GuardFn)b.walk)(p, s, o, u, flags);
        } else if (!b.slot) {
            rc = b.walk(p, s, o, u);
        } else if (b.actor == 1) {
            rc = b.seat(p, c->seat, o, u, flags | MD_FLAG_ACTION_ARM, 1);
        } else if (b.slot <= 50) {
            rc = b.walk(p, s, o, u);
        } else {
            o[MD_OBS_CMD_VX] = (b.slot <= 150) ? 1. : 0.;
            rc = b.nnseat(p, c->seat, o, u);
        }
    }
    if (!b.slot && !rc) {
        memcpy(l, b.actor < 2 ? o + MD_OBS_CMD_VX : s + MD_S_APPLIED_TWIST,
               3 * sizeof(double));
    }
    l[3] = rc;
    l[4] = s[MD_S_GUARD_PHASE];
    l[5] = s[MD_S_FAULT_REASON];
    l[6] = b.slot != 0;
    l[7] = c->pad.armed;
    l[8] = s[MD_S_RISE_FLOW_DONE];
    l[9] = s[MD_S_TASK_MODE];
    if (b.slot && b.actor < 2) {
        b.slot++;
    }
    return rc;
}
