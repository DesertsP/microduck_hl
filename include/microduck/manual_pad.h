/* Hand-controller (Pad) lease, deadband, and session structures.
 *
 * One zero-initialized ManualSession per robot.
 * seq and sent_ms must originate from real upstream controller samples on the
 * same trusted monotonic clock as now_ms.
 */
#ifndef MICRODUCK_MANUAL_PAD_H
#define MICRODUCK_MANUAL_PAD_H

#include "microduck/abi.h"

/* Velocity lease timeout and deadband / range safety bounds. */
#define MD_PAD_LEASE_MS 100
#define MD_PAD_DEADBAND_VX 0.02
#define MD_PAD_DEADBAND_VY 0.02
#define MD_PAD_DEADBAND_WZ 0.06
#define MD_PAD_LIMIT_VX 0.300001
#define MD_PAD_LIMIT_VY 0.180001
#define MD_PAD_LIMIT_WZ 1.300001

typedef struct {
    long long now_ms;
    long long sent_ms;
    long long seq;
    int owner;
    int authorized;
    int stop;
    int emergency;
    double twist[3];
} Pad;

typedef struct {
    long long clock;
    long long sent;
    long long seq;
    long long barrier;
    int owner;
    int armed;
    int fault;
    double target[3];
} Manual;

typedef struct {
    Manual pad;
    double seat[MD_STATE_DIM];
    int sitting;
    int previous_button;
    int recovered;
} ManualSession;

/* Ensure ManualSession always fits inside the Rust robotd 4200-double slot. */
MD_STATIC_ASSERT(sizeof(ManualSession) <= 4200 * sizeof(double), "ManualSession exceeds robotd slot");

API int manual_step(ManualSession *ctx, const double *p, double *s, const double *obs,
                    double *u, const Pad *a, int flags, int button, int seat_permission,
                    SeatStep seat, Transfer transfer);

#endif /* MICRODUCK_MANUAL_PAD_H */
