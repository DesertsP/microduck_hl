/* C11 Controller ABI & 50 Hz Observation/Joint Layout Contract.
 *
 * Designed to be safely included either standalone or immediately after frozen
 * C policy units (policies/night01_main/controller.c or policies/fusion_v1/walk.c.gz).
 */
#ifndef SUPERVISOR_ABI_H
#define SUPERVISOR_ABI_H

#include <math.h>
#include <stddef.h>
#include <string.h>

#ifndef API
#ifdef _WIN32
#define API __declspec(dllexport)
#else
#define API
#endif
#endif

#if defined(__STDC_VERSION__) && __STDC_VERSION__ >= 201112L && !defined(__TINYC__)
#define MD_STATIC_ASSERT(cond, msg) _Static_assert((cond), msg)
#else
#define MD_STATIC_ASSERT(cond, msg) typedef char md_static_assert_##__LINE__[(cond) ? 1 : -1]
#endif

/* Fixed 50 Hz control contract dimensions. */
#define MD_CONTROL_HZ 50
#define MD_CONTROL_DT_MS 20
#define MD_OBS_DIM 61
#define MD_ACT_DIM 14
#define MD_STATE_DIM 4096

/* 61-element observation vector indices (matches deployment-contract.json). */
enum {
    MD_OBS_ANG_VEL_X = 0,
    MD_OBS_ANG_VEL_Y = 1,
    MD_OBS_ANG_VEL_Z = 2,

    MD_OBS_GRAV_X = 3,
    MD_OBS_GRAV_Y = 4,
    MD_OBS_GRAV_Z = 5,

    MD_OBS_JOINT_POS_BASE = 6,   /* 14 joints: 6..19 */
    MD_OBS_JOINT_VEL_BASE = 20,  /* 14 joints: 20..33 */
    MD_OBS_PREV_ACT_BASE = 34,   /* 14 joints: 34..47 */

    MD_OBS_CMD_VX = 48,
    MD_OBS_CMD_VY = 49,
    MD_OBS_CMD_WZ = 50,

    MD_OBS_HEAD_CMD_BASE = 51,   /* 4 head commands: 51..54 */
    MD_OBS_BODY_CMD_BASE = 55    /* 6 body commands: 55..60 */
};

/* 14-element runtime joint / action indices (telemetry skips mouth index 9). */
enum {
    MD_JOINT_LEFT_HIP_YAW = 0,
    MD_JOINT_LEFT_HIP_ROLL = 1,
    MD_JOINT_LEFT_HIP_PITCH = 2,
    MD_JOINT_LEFT_KNEE = 3,
    MD_JOINT_LEFT_ANKLE = 4,

    MD_JOINT_NECK_PITCH = 5,
    MD_JOINT_HEAD_PITCH = 6,
    MD_JOINT_HEAD_YAW = 7,
    MD_JOINT_HEAD_ROLL = 8,

    MD_JOINT_RIGHT_HIP_YAW = 9,
    MD_JOINT_RIGHT_HIP_ROLL = 10,
    MD_JOINT_RIGHT_HIP_PITCH = 11,
    MD_JOINT_RIGHT_KNEE = 12,
    MD_JOINT_RIGHT_ANKLE = 13
};

/* Permission / health bitmask bounds shared across command supervisor and seat units. */
#define MD_FLAGS_MAX 127
#define MD_FLAG_ACTION_ARM 128

/* Standard C controller function-pointer types. */
typedef int (*WalkFn)(const double *params, double *state, const double *obs, double *out);
typedef int (*GuardFn)(const double *params, double *state, const double *obs, double *out,
                       int flags);
typedef int (*SeatStep)(const double *params, double *seat_state, const double *obs, double *out,
                        int flags, int slot);
typedef int (*Transfer)(const double *seat_state, double *walk_state);
typedef int (*TaskFn)(const double *params, double *state, const double *obs, double *out,
                      int flags, int bits, int owner, int seq);

#endif /* SUPERVISOR_ABI_H */
