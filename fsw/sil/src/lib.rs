//! Software-in-the-loop (FW-3 WP7): the Rust flight core behind a C ABI, so
//! Simulink's `harness_closed_loop` (SIL variant, `fsw_host == 2`) can fly
//! its plant with it. See `include/fc_sil.h` for the interface and the
//! array layouts (the CSV test-vector column order).

use fc_core::control_loop::{ControlLoop, CoreParams};
use fc_msgs::{BaroSample, BatteryStatus, GpsFix, ImuSample, MagSample, RcInput};
use fc_vectors::{params, Params};
use std::ffi::{c_char, c_int, c_void, CStr};
use std::path::Path;

pub const IMU_LEN: usize = 14;
pub const MAG_LEN: usize = 6;
pub const BARO_LEN: usize = 4;
pub const GPS_LEN: usize = 16;
pub const RC_LEN: usize = 20;
pub const BATTERY_LEN: usize = 4;
pub const CMD_LEN: usize = 11;
pub const MODE_LEN: usize = 5;

/// The parameter sets from a `<run>_fsw_params.json`-style file.
pub fn load_params(path: &Path) -> CoreParams {
    let j = Params::load(path);
    CoreParams {
        est: params::est_params(&j.sub("est")),
        ml: params::ml_params(&j.sub("ml")),
        pos: params::pos_params(&j.sub("pos")),
        att: params::att_params(&j.sub("att")),
        rate: params::rate_params(&j.sub("rate")),
        alloc: params::alloc_params(&j.sub("alloc")),
    }
}

fn b(x: f64) -> bool {
    x != 0.0
}
fn v3(a: &[f64]) -> [f32; 3] {
    [a[0] as f32, a[1] as f32, a[2] as f32]
}

pub fn imu_from(a: &[f64]) -> ImuSample {
    ImuSample {
        t_us: a[0] as u64,
        gyro_b: v3(&a[1..4]),
        accel_b: v3(&a[4..7]),
        gyro_raw_b: v3(&a[7..10]),
        temp_c: a[10] as f32,
        clip_count: a[11] as u16,
        valid: b(a[12]),
        instance: a[13] as u8,
    }
}

pub fn mag_from(a: &[f64]) -> MagSample {
    MagSample {
        t_us: a[0] as u64,
        field_b: v3(&a[1..4]),
        valid: b(a[4]),
        instance: a[5] as u8,
    }
}

pub fn baro_from(a: &[f64]) -> BaroSample {
    BaroSample {
        t_us: a[0] as u64,
        pressure_pa: a[1] as f32,
        temp_c: a[2] as f32,
        valid: b(a[3]),
    }
}

pub fn gps_from(a: &[f64]) -> GpsFix {
    GpsFix {
        t_us: a[0] as u64,
        lat_rad: a[1],
        lon_rad: a[2],
        alt_m: a[3] as f32,
        vel_n: v3(&a[4..7]),
        h_acc_m: a[7] as f32,
        v_acc_m: a[8] as f32,
        s_acc_mps: a[9] as f32,
        num_sats: a[10] as u8,
        fix_type: a[11] as u8,
        valid: b(a[12]),
    }
}

pub fn rc_from(a: &[f64]) -> RcInput {
    RcInput {
        t_us: a[0] as u64,
        channels: core::array::from_fn(|i| a[1 + i] as f32),
        rssi: a[17] as u8,
        failsafe: b(a[18]),
        valid: b(a[19]),
    }
}

pub fn battery_from(a: &[f64]) -> BatteryStatus {
    BatteryStatus {
        t_us: a[0] as u64,
        voltage_v: a[1] as f32,
        current_a: a[2] as f32,
        valid: b(a[3]),
    }
}

/// One step on flat arrays; writes `cmd` and `mode`.
#[allow(clippy::too_many_arguments)]
pub fn step_arrays(
    cl: &mut ControlLoop,
    imu: &[f64],
    mag: &[f64],
    baro: &[f64],
    gps: &[f64],
    rc: &[f64],
    battery: &[f64],
    cmd: &mut [f64],
    mode: &mut [f64],
) {
    cl.inputs.mag = mag_from(mag);
    cl.inputs.baro = baro_from(baro);
    cl.inputs.gps = gps_from(gps);
    cl.inputs.rc = rc_from(rc);
    cl.inputs.battery = battery_from(battery);
    let (c, _) = cl.step(&imu_from(imu), |_| {});
    cmd[0] = c.t_us as f64;
    for i in 0..8 {
        cmd[1 + i] = c.motor[i] as f64;
    }
    cmd[9] = c.num_motors as f64;
    cmd[10] = c.armed as u8 as f64;
    let m = cl.outputs().mode;
    mode[0] = m.t_us as f64;
    mode[1] = m.mode as f64;
    mode[2] = m.armed as u8 as f64;
    mode[3] = m.flags as f64;
    mode[4] = m.failsafe_reason as f64;
}

fn create(path: &Path) -> *mut c_void {
    let r = std::panic::catch_unwind(|| ControlLoop::with_params(load_params(path)));
    match r {
        Ok(Ok(cl)) => Box::into_raw(Box::new(cl)) as *mut c_void,
        Ok(Err(e)) => {
            eprintln!("fc_sil_create: no mixer for this frame: {e:?}");
            std::ptr::null_mut()
        }
        Err(_) => {
            eprintln!("fc_sil_create: could not load {}", path.display());
            std::ptr::null_mut()
        }
    }
}

/// See `fc_sil.h`.
///
/// # Safety
/// `path` must be a valid NUL-terminated string.
#[no_mangle]
pub unsafe extern "C" fn fc_sil_create(path: *const c_char) -> *mut c_void {
    if path.is_null() {
        return std::ptr::null_mut();
    }
    let p = CStr::from_ptr(path).to_string_lossy().into_owned();
    create(Path::new(&p))
}

/// See `fc_sil.h`.
#[no_mangle]
pub extern "C" fn fc_sil_create_env() -> *mut c_void {
    match std::env::var("FC_SIL_PARAMS") {
        Ok(p) => create(Path::new(&p)),
        Err(_) => {
            eprintln!("fc_sil_create_env: FC_SIL_PARAMS is not set");
            std::ptr::null_mut()
        }
    }
}

/// See `fc_sil.h`.
///
/// # Safety
/// `h` must come from `fc_sil_create*` and not be used afterwards.
#[no_mangle]
pub unsafe extern "C" fn fc_sil_destroy(h: *mut c_void) {
    if !h.is_null() {
        drop(Box::from_raw(h as *mut ControlLoop));
    }
}

/// See `fc_sil.h`.
///
/// # Safety
/// `h` from `fc_sil_create*`; every array at least its documented length.
#[no_mangle]
pub unsafe extern "C" fn fc_sil_step(
    h: *mut c_void,
    imu: *const f64,
    mag: *const f64,
    baro: *const f64,
    gps: *const f64,
    rc: *const f64,
    battery: *const f64,
    cmd: *mut f64,
    mode: *mut f64,
) -> c_int {
    if h.is_null() {
        return -1;
    }
    let cl = &mut *(h as *mut ControlLoop);
    let s = |p: *const f64, n| std::slice::from_raw_parts(p, n);
    step_arrays(
        cl,
        s(imu, IMU_LEN),
        s(mag, MAG_LEN),
        s(baro, BARO_LEN),
        s(gps, GPS_LEN),
        s(rc, RC_LEN),
        s(battery, BATTERY_LEN),
        std::slice::from_raw_parts_mut(cmd, CMD_LEN),
        std::slice::from_raw_parts_mut(mode, MODE_LEN),
    );
    0
}
