/* C interface of the Rust flight core for software-in-the-loop (FW-3 WP7).
 * Built by `cargo build --release -p sil` (fsw/target/release/libfc_sil.a)
 * and called from harness_closed_loop's SIL variant (fsw_host == 2).
 *
 * Messages are flat double arrays in ICD bus field order, vectors expanded,
 * the same columns as the CSV test vectors (models/test-vectors/README.md):
 *   imu     14: t_us, gyro_b[3], accel_b[3], gyro_raw_b[3], temp_c, clip_count, valid, instance
 *   mag      6: t_us, field_b[3], valid, instance
 *   baro     4: t_us, pressure_pa, temp_c, valid
 *   gps     16: t_us, lat_rad, lon_rad, alt_m, vel_n[3], h_acc_m, v_acc_m, s_acc_mps,
 *               num_sats, fix_type, valid   (13 used; length 16 leaves room)
 *   rc      20: t_us, channels[16], rssi, failsafe, valid
 *   battery  4: t_us, voltage_v, current_a, valid
 *   cmd     11: t_us, motor[8], num_motors, armed          (output, ICD-004)
 *   mode     5: t_us, mode, armed, flags, failsafe_reason  (output, ICD-003)
 */
#ifndef FC_SIL_H
#define FC_SIL_H

#ifdef __cplusplus
extern "C" {
#endif

/* Create the core from a parameter file: JSON with the models' parameter
 * structs est, rate, att, pos, ml, alloc (as harness_closed_loop's
 * <run>_fsw_params.json). Returns a handle, or 0 on error (message on
 * stderr). */
void *fc_sil_create(const char *params_json_path);

/* Create from the file named by the FC_SIL_PARAMS environment variable. */
void *fc_sil_create_env(void);

void fc_sil_destroy(void *h);

/* One 1 kHz step. Returns 0, or -1 for a null handle. */
int fc_sil_step(void *h, const double *imu, const double *mag, const double *baro,
                const double *gps, const double *rc, const double *battery,
                double *cmd, double *mode);

#ifdef __cplusplus
}
#endif

#endif
