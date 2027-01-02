/* Real-time command supervisor appended to verified frozen policies/fusion_v1/walk.c.gz.
 *
 * One zero-initialized ManualSession per robot.
 * seq and sent_ms are from the last real sample, never the policy tick.
 * sent_ms uses the same trusted monotonic timebase as now_ms.
 *
 * Compile-time configuration switches:
 *   - MD_ENABLE_RISE_DAMPING=1      Use m03 damped_rise() during fall recovery.
 *   - MD_RUNTIME_DAMPING_TOGGLE=1   Select rise_flow vs damped_rise via md_damping_enabled.
 *   - MD_SUPERVISED_RISE_LEASE=1    Defer post-fall lease checks to robotd supervisor.
 */
#include "supervisor/abi.h"
#include "supervisor/command_session.h"
#include "supervisor/fusion_state.h"

#if defined(MD_ENABLE_RISE_DAMPING) && MD_ENABLE_RISE_DAMPING
#define MD_RISE_STEP(p, s, o, u, flags, go) damped_rise((p), (s), (o), (u), (flags), (go))
#elif defined(MD_RUNTIME_DAMPING_TOGGLE) && MD_RUNTIME_DAMPING_TOGGLE
static int md_damping_enabled = 0;
#define MD_RISE_STEP(p, s, o, u, flags, go) \
    (md_damping_enabled ? damped_rise : rise_flow)((p), (s), (o), (u), (flags), (go))
#else
#define MD_RISE_STEP(p, s, o, u, flags, go) rise_flow((p), (s), (o), (u), (flags), (go))
#endif

static void disarm(Manual *m, long long now) {
    m->armed = 0;
    m->barrier = now;
    memset(m->target, 0, sizeof(m->target));
}

static int centered(const double *v) {
    return fabs(v[0]) <= MD_CMD_DEADBAND_VX && fabs(v[1]) <= MD_CMD_DEADBAND_VY &&
           fabs(v[2]) <= MD_CMD_DEADBAND_WZ;
}

/* An accepted neutral sample after a stop is required before motion.
 * The upstream deadman and owner lease can always expire earlier.
 */
static int pad_tick(Manual *m, const Pad *a, int inhibit) {
    if (m->fault || a->emergency || a->now_ms < m->clock || a->sent_ms < 0 ||
        a->sent_ms > a->now_ms || a->seq < 0) {
        m->fault = 1;
        return FAULT_NO_WRITE;
    }
    m->clock = a->now_ms;
    if (!a->authorized || a->stop || a->owner <= 0) {
        disarm(m, m->clock);
        return APPLIED;
    }
    if (inhibit) {
        disarm(m, m->clock);
        /* During an exclusive action only a live owner can renew the lease. */
        if (a->owner == m->owner && a->seq > m->seq && a->sent_ms >= m->sent &&
            m->clock - a->sent_ms < MD_CMD_LEASE_MS) {
            m->seq = a->seq;
            m->sent = a->sent_ms;
        }
        return APPLIED;
    }
    if (m->owner != a->owner) {
        if (m->owner) {
            disarm(m, m->clock);
        }
        m->owner = a->owner;
        m->seq = m->sent = 0;
    }
    int fresh = a->seq > m->seq && a->sent_ms >= m->sent &&
                m->clock - a->sent_ms < MD_CMD_LEASE_MS;
    /* At the deadline a new sample may replace the old one atomically. */
    long long age = m->clock - m->sent;
    if (m->armed && (age > MD_CMD_LEASE_MS || (age == MD_CMD_LEASE_MS && !fresh))) {
        disarm(m, m->clock);
    }
    if (!fresh) {
        return APPLIED;
    }
    m->seq = a->seq;
    m->sent = a->sent_ms;
    for (int i = 0; i < 3; i++) {
        if (!valid_number(a->twist[i])) {
            m->fault = 1;
            return FAULT_NO_WRITE;
        }
    }
    if (fabs(a->twist[0]) > MD_CMD_LIMIT_VX || fabs(a->twist[1]) > MD_CMD_LIMIT_VY ||
        fabs(a->twist[2]) > MD_CMD_LIMIT_WZ) {
        m->fault = 1;
        return FAULT_NO_WRITE;
    }
    if (!m->armed && a->sent_ms > m->barrier && centered(a->twist)) {
        m->armed = 1;
    }
    if (m->armed) {
        if (centered(a->twist)) {
            memset(m->target, 0, sizeof(m->target));
        } else {
            memcpy(m->target, a->twist, sizeof(m->target));
        }
    }
    return APPLIED;
}

/* seat_permission is the independent posture-slot grant, maintained through
 * handoff. flags supplies health and separate rise/clearance grants.
 */
API int manual_step(ManualSession *ctx, const double *p, double *s, const double *obs,
                    double *u, const Pad *a, int flags, int button, int seat_permission,
                    SeatStep seat, Transfer transfer) {
    Manual *m = &ctx->pad;
    double o[MD_OBS_DIM];
    if (s[MD_S_GUARD_PHASE] == LOCKOUT || s[MD_S_TASK_MODE] == BLOCKED_R) {
        return FAULT_NO_WRITE;
    }
    if (flags < 0 || flags > MD_FLAGS_MAX || !check_input(obs, flags)) {
        return block_r(s, MD_BLOCK_BAD_INPUT);
    }
    int down = s[MD_S_GUARD_PHASE] == FALLEN || s[MD_S_GUARD_PHASE] == RISE ||
               s[MD_S_GUARD_PHASE] == NEUTRAL || s[MD_S_GUARD_PHASE] == RECOVERED;
    if (pad_tick(m, a, down || ctx->sitting)) {
        return block_r(s, MD_BLOCK_SESSION_FAULT);
    }
    memcpy(o, obs, sizeof(o));
    memcpy(o + MD_OBS_CMD_VX, m->target, sizeof(m->target));
    int edge = button && !ctx->previous_button;
    ctx->previous_button = button;
    if (edge && seat_permission && (flags & CLEAR) && a->seq == m->seq &&
        a->sent_ms == m->sent && !down && !ctx->sitting && m->armed &&
        centered(m->target) && stable_r(o) && !s[MD_S_TASK_RECOVERY_USED]) {
        memset(ctx->seat, 0, sizeof(ctx->seat));
        ctx->sitting = 1;
        disarm(m, m->clock);
    }
    if (ctx->sitting) {
        double gx = o[MD_OBS_GRAV_X];
        double gy = o[MD_OBS_GRAV_Y];
        double gz = o[MD_OBS_GRAV_Z];
        if (!seat || !transfer || !seat_permission || !(flags & CLEAR) || !a->authorized ||
            a->stop || a->owner != m->owner || m->clock - m->sent >= MD_CMD_LEASE_MS ||
            -gz < MD_SEAT_MIN_UPRIGHT_COS * sqrt(gx * gx + gy * gy + gz * gz)) {
            return block_r(s, MD_BLOCK_SEAT_REVOKED);
        }
        if (!ctx->seat[MD_SEAT_DONE]) {
            int rc = seat(p, ctx->seat, o, u, flags | MD_FLAG_ACTION_ARM, 1);
            return rc ? block_r(s, MD_BLOCK_SEAT_STEP_FAILED) : APPLIED;
        }
        /* Match frozen seat handoff: retain balance history; retire completed settle window. */
        if (s[MD_S_SEAT_SETTLE_TICKS] > MD_SEAT_SETTLE_RETIRE_TICKS) {
            s[MD_S_SEAT_SETTLE_TICKS] = 0.;
        }
        if (!transfer(ctx->seat, s)) {
            return block_r(s, MD_BLOCK_SEAT_TRANSFER_FAILED);
        }
        s[MD_S_HANDOFF_ACTIVE] = 1.;
        memcpy(s + MD_S_HANDOFF_PREV_ACT, o + MD_OBS_PREV_ACT_BASE,
               MD_ACT_DIM * sizeof(double));
        s[MD_S_HANDOFF_BLEND_A] = s[MD_S_HANDOFF_BLEND_B] = 0.;
        ctx->sitting = 0;
    }
    if (down) {
#if defined(MD_SUPERVISED_RISE_LEASE) && MD_SUPERVISED_RISE_LEASE
        if (a->stop || a->emergency) {
            flags &= ~ENABLE_RISE;
        }
#else
        if (!a->authorized || a->stop || a->owner != m->owner ||
            m->clock - m->sent >= MD_CMD_LEASE_MS) {
            flags &= ~ENABLE_RISE;
        }
#endif
        if (!s[MD_S_RISE_FLOW_DONE]) {
            return MD_RISE_STEP(p, s, o, u, flags, 0);
        }
        if ((flags & REQUIRED) != REQUIRED) {
            return block_r(s, MD_BLOCK_HEALTH_MISSING);
        }
        s[MD_S_GUARD_PHASE] = NORMAL;
        s[MD_S_GUARD_SUBSTATE] = 0.;
        s[MD_S_HANDOFF_ACTIVE] = s[MD_S_HANDOFF_FROM_RISE] = 1.;
        memcpy(s + MD_S_HANDOFF_PREV_ACT, s + MD_S_RISE_FLOW_ACT,
               MD_ACT_DIM * sizeof(double));
        s[MD_S_TASK_MODE] = RETURN_R;
        ctx->recovered = 1;
    }
    if (ctx->recovered) {
        if (centered(o + MD_OBS_CMD_VX)) {
            s[MD_S_LAUNCH_RAMP_A] = s[MD_S_LAUNCH_RAMP_B] = s[MD_S_LAUNCH_RAMP_C] = 0.;
        } else {
            launch_d(o, s, launch_g);
        }
    }
    memcpy(s + MD_S_APPLIED_TWIST, o + MD_OBS_CMD_VX, 3 * sizeof(double));
    int rc = candidate(p, s, o, u);
    if (s[MD_S_GUARD_PHASE] == FALLEN) {
        disarm(m, m->clock);
        if (s[MD_S_TASK_RECOVERY_USED]) {
            return block_r(s, MD_BLOCK_REPEAT_FALL);
        }
        s[MD_S_TASK_MODE] = DOWN_R;
    }
    return rc;
}
