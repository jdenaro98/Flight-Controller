/* See fc_hil_sim.h. */
#include "fc_hil_sim.h"
#include "fc_hil.h"
#include <stddef.h>

static void *board = NULL;

void fc_hil_sim_start(void)
{
    fc_hil_sim_term();
    board = fc_hil_open_env();
}

void fc_hil_sim_term(void)
{
    if (board != NULL) {
        fc_hil_close(board);
        board = NULL;
    }
}

int fc_hil_sim_step(const double *imu, const double *mag, const double *baro,
                    const double *gps, const double *rc, const double *battery,
                    double *cmd, double *mode)
{
    if (board == NULL) {
        return -1;
    }
    return fc_hil_step(board, imu, mag, baro, gps, rc, battery, cmd, mode);
}
