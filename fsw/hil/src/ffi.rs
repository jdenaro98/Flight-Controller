//! The C interface (`include/fc_hil.h`), called by Simulink's HIL variant.

use crate::port::{self, LINK_BAUD};
use crate::session::{Inputs, Session};
use crate::{params, Error, Result};
use fc_msgs::FlightMode;
use fc_sil::{
    baro_from, battery_from, gps_from, imu_from, mag_from, rc_from, BARO_LEN, BATTERY_LEN, CMD_LEN,
    GPS_LEN, IMU_LEN, MAG_LEN, MODE_LEN, RC_LEN,
};
use std::ffi::{c_char, c_int, c_void, CStr};
use std::path::Path;

struct Handle {
    session: Session,
    mode: FlightMode,
    /// A step went unanswered: the session is over, later steps fail at once.
    dead: bool,
}

fn open(port: &str) -> Result<Handle> {
    let mut session = Session::new(port::open(port, LINK_BAUD)?);
    session.start()?;
    Ok(Handle {
        session,
        mode: FlightMode::default(),
        dead: false,
    })
}

fn into_ptr(what: &str, r: Result<Handle>) -> *mut c_void {
    match r {
        Ok(h) => Box::into_raw(Box::new(h)) as *mut c_void,
        Err(e) => {
            eprintln!("{what}: {e}");
            std::ptr::null_mut()
        }
    }
}

/// See `fc_hil.h`.
///
/// # Safety
/// `port` must be null or a valid NUL-terminated string.
#[no_mangle]
pub unsafe extern "C" fn fc_hil_open(port: *const c_char) -> *mut c_void {
    let name = if port.is_null() {
        String::new()
    } else {
        CStr::from_ptr(port).to_string_lossy().into_owned()
    };
    into_ptr("fc_hil_open", open(&name))
}

/// See `fc_hil.h`.
#[no_mangle]
pub extern "C" fn fc_hil_open_env() -> *mut c_void {
    into_ptr("fc_hil_open_env", open_env())
}

fn open_env() -> Result<Handle> {
    if let Ok(json) = std::env::var("FC_HIL_PARAMS") {
        let d = std::panic::catch_unwind(|| params::differences(Path::new(&json)))
            .map_err(|_| Error::Setup(format!("could not load {json}")))?;
        if !d.is_empty() {
            return Err(Error::Setup(format!(
                "the simulation's flight software parameters aren't the ones built into the \
                 hil firmware (parameter upload comes in M7):\n  {}",
                d.join("\n  ")
            )));
        }
    }
    open(&std::env::var("FC_HIL_PORT").unwrap_or_default())
}

/// See `fc_hil.h`.
///
/// # Safety
/// `h` must come from `fc_hil_open*` and not be used afterwards.
#[no_mangle]
pub unsafe extern "C" fn fc_hil_close(h: *mut c_void) {
    if !h.is_null() {
        // Dropping the session stops it.
        drop(Box::from_raw(h as *mut Handle));
    }
}

/// See `fc_hil.h`.
///
/// # Safety
/// `h` from `fc_hil_open*`; every array at least its documented length.
#[no_mangle]
pub unsafe extern "C" fn fc_hil_step(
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
    let h = &mut *(h as *mut Handle);
    if h.dead {
        return -2;
    }
    let s = |p: *const f64, n| std::slice::from_raw_parts(p, n);
    let inputs = Inputs {
        imu: imu_from(s(imu, IMU_LEN)),
        mag: mag_from(s(mag, MAG_LEN)),
        baro: baro_from(s(baro, BARO_LEN)),
        gps: gps_from(s(gps, GPS_LEN)),
        rc: rc_from(s(rc, RC_LEN)),
        battery: battery_from(s(battery, BATTERY_LEN)),
    };
    let c = match h.session.step(&inputs) {
        Ok(c) => c,
        Err(e) => {
            eprintln!("fc_hil_step: {e}");
            h.dead = true;
            let _ = h.session.stop();
            return -2;
        }
    };
    if let Some(m) = h.session.take_modes().pop() {
        h.mode = m;
    }
    let cmd = std::slice::from_raw_parts_mut(cmd, CMD_LEN);
    cmd[0] = c.t_us as f64;
    for (o, m) in cmd[1..9].iter_mut().zip(c.motor) {
        *o = f64::from(m);
    }
    cmd[9] = f64::from(c.num_motors);
    cmd[10] = f64::from(u8::from(c.armed));
    let m = h.mode;
    std::slice::from_raw_parts_mut(mode, MODE_LEN).copy_from_slice(&[
        m.t_us as f64,
        f64::from(m.mode),
        f64::from(u8::from(m.armed)),
        f64::from(m.flags),
        f64::from(m.failsafe_reason),
    ]);
    0
}
