/* Passive diagnostic only. No output modification, no reset of controller state.
 * Carry one separate unsigned per controller. Clear it on a mode change or
 * missed update. For the intervention cohort, enabled starts at first action.
 * Exact zero command is the registered stop in these development tasks. */
static int slip_stop_warning(unsigned *previous, const double *o, int enabled) {
    double w2 = 0., e2 = 0.;
    if (!enabled || o[48] != 0. || o[49] != 0. || o[50] != 0.) {
        *previous = 0;
        return 0;
    }
    int j;
    for (j=0; j<3; j++) w2 += o[j]*o[j];
    for (j=0; j<10; j++) {
        int i = j < 5 ? j : j+4;
        double residual = o[34+i] - o[6+i];
        e2 += residual*residual;
    }
    unsigned hit = (w2 >= 9. && e2 >= 1.3*1.3);
    int warning = hit && *previous;
    *previous = hit;
    return warning;
}
