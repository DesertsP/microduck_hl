/* Predictive sagittal rise-damping constants (Fusion m03).
 *
 * Projects sagittal gravity 95 ms ahead during the upright-approach phase of a
 * rise and damps hip-pitch / neck-pitch targets while preserving joint margins.
 */
#ifndef SUPERVISOR_RISE_DAMPING_H
#define SUPERVISOR_RISE_DAMPING_H

#define MD_DAMP_PREDICT_LEAD_S 0.095
#define MD_DAMP_GRAV_X_OFFSET 0.10
#define MD_DAMP_GRAV_X_SPAN 0.22
#define MD_DAMP_GRAV_Z_START -0.78
#define MD_DAMP_GRAV_Z_SPAN 0.15

#define MD_DAMP_HIP_PITCH_GAIN 0.14
#define MD_DAMP_NECK_PITCH_GAIN 0.35

#endif /* SUPERVISOR_RISE_DAMPING_H */
