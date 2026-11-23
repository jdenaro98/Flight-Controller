/* harness_closed_loop's SIL glue (FW-3 WP7): one Rust flight core per
 * simulation, held here so the MATLAB Function block `fsw/fsw_sil/fc_sil`
 * only passes arrays. The model's custom code (set by fly_closed_loop.m
 * when fsw_host == 2) calls fc_sil_sim_start at simulation start and
 * fc_sil_sim_term at the end. Array layouts: fsw/sil/include/fc_sil.h. */
#ifndef FC_SIL_SIM_H
#define FC_SIL_SIM_H

/* Creates the core from the file named by FC_SIL_PARAMS. */
void fc_sil_sim_start(void);
void fc_sil_sim_term(void);
/* One 1 kHz step. Returns 0, or -1 when no core is running (start failed). */
int fc_sil_sim_step(const double *imu, const double *mag, const double *baro,
                    const double *gps, const double *rc, const double *battery,
                    double *cmd, double *mode);

#endif
