/* harness_closed_loop's HIL glue (M6 WP5): one board session per simulation,
 * held here so the MATLAB Function block `fsw/fsw_hil/fc_hil` only passes
 * arrays. The model's custom code (set by fly_closed_loop.m when
 * fsw_host == 3) calls fc_hil_sim_start at simulation start and
 * fc_hil_sim_term at the end. Array layouts: fsw/sil/include/fc_sil.h. */
#ifndef FC_HIL_SIM_H
#define FC_HIL_SIM_H

/* Opens the port named by FC_HIL_PORT and starts a session. */
void fc_hil_sim_start(void);
void fc_hil_sim_term(void);
/* One 1 kHz step. Returns 0, -1 when no session is open (start failed), or
 * -2 when the board stopped answering. */
int fc_hil_sim_step(const double *imu, const double *mag, const double *baro,
                    const double *gps, const double *rc, const double *battery,
                    double *cmd, double *mode);

#endif
