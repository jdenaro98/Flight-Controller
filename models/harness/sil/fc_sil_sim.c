/* See fc_sil_sim.h. */
#include "fc_sil_sim.h"
#include "fc_sil.h"
#include <stddef.h>

static void *core = NULL;

void fc_sil_sim_start(void)
{
    fc_sil_sim_term();
    core = fc_sil_create_env();
}

void fc_sil_sim_term(void)
{
    if (core != NULL) {
        fc_sil_destroy(core);
        core = NULL;
    }
}

int fc_sil_sim_step(const double *imu, const double *mag, const double *baro,
                    const double *gps, const double *rc, const double *battery,
                    double *cmd, double *mode)
{
    if (core == NULL) {
        return -1;
    }
    return fc_sil_step(core, imu, mag, baro, gps, rc, battery, cmd, mode);
}
