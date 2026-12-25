/* C interface of the flight controller in the loop (M6 WP4, ICD-007 "HIL").
 * Built by `cargo build --release -p hil` (fsw/target/release/libfc_hil.dylib,
 * .so on Linux) and called from harness_closed_loop's HIL variant
 * (fsw_host == 3). The step has the arguments and array layouts of
 * fc_sil_step: see fsw/sil/include/fc_sil.h.
 *
 * `mode` is the newest FlightMode the board has sent. It sends one on a
 * change (at most every 10 ms) and every 100 ms, and it arrives with the
 * step after its own, so read its t_us; the commands are exact per step.
 */
#ifndef FC_HIL_H
#define FC_HIL_H

#ifdef __cplusplus
extern "C" {
#endif

/* Open the link and start a session: the board's flight core goes back to
 * its boot state. port: a serial port, "virtual" for a software board, or
 * NULL/"" for the one ST-LINK connected. Returns a handle, or 0 on error
 * (message on stderr). */
void *fc_hil_open(const char *port);

/* fc_hil_open on the port named by FC_HIL_PORT. If FC_HIL_PARAMS names a
 * parameter file (fc_sil_create's), those parameters are uploaded first (M7);
 * otherwise the board flies the last ones it got since power-up, or the
 * built-in quad. */
void *fc_hil_open_env(void);

/* Stop the session (motors off) and close the port. */
void fc_hil_close(void *h);

/* One 1 kHz step: sends the sensors, waits for the board's command. Returns
 * 0, -1 for a null handle, or -2 when the board didn't answer within 100 ms
 * (the session is over; every later step returns -2 too). */
int fc_hil_step(void *h, const double *imu, const double *mag, const double *baro,
                const double *gps, const double *rc, const double *battery,
                double *cmd, double *mode);

#ifdef __cplusplus
}
#endif

#endif
