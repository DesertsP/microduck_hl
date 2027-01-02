/* Named state-buffer offsets for the frozen Fusion walk/sit C units.
 *
 * All indices are verified directly against research/fusion/frozen/{walk,sit}.c.gz.
 * Using these macros replaces raw magic offsets (e.g. s[3600], s[3753], seat[902])
 * while preserving 100% bit-exact layout compatibility with the frozen C units.
 */
#ifndef MICRODUCK_FUSION_STATE_H
#define MICRODUCK_FUSION_STATE_H

/* Walk controller state buffer s[4096] offsets. */
enum {
    /* Guard state machine core slots. */
    MD_S_GUARD_PHASE = 0,          /* enum GuardPhase: NORMAL..LOCKOUT */
    MD_S_RISE_STARTED = 2,         /* 1 once a rise attempt has started */
    MD_S_RECOVERED_HOLD = 6,       /* ticks held in RECOVERED */
    MD_S_GUARD_SUBSTATE = 8,       /* internal guard sub-phase / timer */
    MD_S_FAULT_REASON = 9,         /* last block/lockout reason code */

    /* Post-seat braking window counter (retires after > 32 ticks). */
    MD_S_BRAKE_WINDOW_TICKS = 1860,

    /* Handoff / balance-history transfer block. */
    MD_S_HANDOFF_ACTIVE = 3200,
    MD_S_HANDOFF_FROM_RISE = 3201,
    MD_S_HANDOFF_PREV_ACT = 3208,  /* 14 doubles: 3208..3221 */
    MD_S_HANDOFF_BLEND_A = 3240,
    MD_S_HANDOFF_BLEND_B = 3480,

    /* Task manager block (r = s + 3600). */
    MD_S_TASK_MODE = 3600,         /* r[0]: enum ModeR (ORIGINAL_R..BLOCKED_R) */
    MD_S_TASK_RECOVERY_USED = 3606,/* r[6]: one-shot recovery record */
    MD_S_LAUNCH_RAMP_A = 3609,     /* r[9]: post-recovery launch ramp */
    MD_S_LAUNCH_RAMP_B = 3610,     /* r[10] */
    MD_S_LAUNCH_RAMP_C = 3612,     /* r[12] */
    MD_S_APPLIED_TWIST = 3613,     /* r[13..15]: auditable applied [vx, vy, wz] */

    /* Continuous rise-flow block. */
    MD_S_RISE_FLOW_ACTIVE = 3750,
    MD_S_RISE_FLOW_DONE = 3753,    /* 1 when rise_flow has reached handoff */
    MD_S_RISE_FLOW_ACT = 3754      /* 14 doubles: 3754..3767 */
};

/* Seat controller state buffer seat[4096] offsets. */
enum {
    MD_SEAT_DONE = 902             /* non-zero when sit-to-stand completes */
};

/* Thresholds and constants mirrored from frozen chain.c / manual.c. */
#define MD_BRAKE_WINDOW_RETIRE_TICKS 32.0
#define MD_SEAT_MIN_UPRIGHT_COS 0.68

/* Block/fault diagnostic reason codes emitted by manual_step(). */
enum {
    MD_BLOCK_HEALTH_MISSING = 2,
    MD_BLOCK_BAD_INPUT = 30,
    MD_BLOCK_PAD_FAULT = 31,
    MD_BLOCK_REPEAT_FALL = 33,
    MD_BLOCK_SEAT_REVOKED = 41,
    MD_BLOCK_SEAT_STEP_FAILED = 42,
    MD_BLOCK_SEAT_TRANSFER_FAILED = 43
};

#endif /* MICRODUCK_FUSION_STATE_H */
