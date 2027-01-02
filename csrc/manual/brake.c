/* Project sagittal gravity 95 ms ahead. Only change the delivered action
 * during a rise, keeping the frozen policy history and its joint margins.
 */
#include "microduck/abi.h"
#include "microduck/rise_brake.h"

static int damped_rise(const double *p, double *s, double *o, double *u, int flags, int go) {
    int rc = rise_flow(p, s, o, u, flags, go);
    if (rc || o[MD_OBS_GRAV_Z] > MD_BRAKE_GRAV_Z_START) {
        return rc;
    }
    double h =
        bound((-o[MD_OBS_GRAV_X] - MD_BRAKE_PREDICT_LEAD_S * o[MD_OBS_ANG_VEL_Y] -
               MD_BRAKE_GRAV_X_OFFSET) /
                  MD_BRAKE_GRAV_X_SPAN,
              0., 1.) *
        bound((-o[MD_OBS_GRAV_Z] - (-MD_BRAKE_GRAV_Z_START)) / MD_BRAKE_GRAV_Z_SPAN, 0., 1.);
    if (h > 0.) {
        u[MD_JOINT_LEFT_HIP_PITCH] -= MD_BRAKE_HIP_PITCH_GAIN * h;
        u[MD_JOINT_RIGHT_HIP_PITCH] += MD_BRAKE_HIP_PITCH_GAIN * h;
        u[MD_JOINT_NECK_PITCH] += MD_BRAKE_NECK_PITCH_GAIN * h;
        inside(s, u, 1.);
    }
    return rc;
}
