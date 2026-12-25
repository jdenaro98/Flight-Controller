//! Flight mode logic (FW-3 WP5): the Rust port of Simulink model 10,
//! `fsw_mode_logic` (`models/fsw/mode_logic_step.m`). 500 Hz.
//!
//! Each step: RC and battery in; arming (switch rising edge, all checks
//! passing) and disarming (switch low, or landed for a while); failsafes
//! (RC loss, battery, geofence; they hold until the mode switch moves); the
//! active mode (the requested one, degraded to what the estimator
//! supports); its setpoints; the land detector; the hover-thrust estimate.
//!
//! The scheduler routes by `FlightMode.flags` (ICD-003): the attitude
//! controller takes the position controller's setpoint while bit2 is set
//! and [`ModeOutputs::att_sp`] otherwise; the rate controller takes the
//! attitude controller's output while bit1 is set and
//! [`ModeOutputs::rate_sp`] otherwise.
//!
//! This follows the `.m` file line by line; read that for the reasoning.

use crate::math::{self, qmul, quat_to_dcm, Quat};
use fc_msgs::control::mode::{
    ACRO, ALT_HOLD, ANGLE, AUTOTUNE, DISARMED, FAILSAFE, LAND, POS_HOLD, RTL,
};
use fc_msgs::{
    AttitudeSetpoint, BatteryStatus, FlightMode, ModeLogicStatus, PositionSetpoint, RateSetpoint,
    RcInput, TorqueThrustDemand, VehicleState,
};
use fc_params::MlParams;

const FS_RC: u8 = 1;
const FS_BATT: u8 = 2;
const FS_EST: u8 = 3;
const FS_FENCE: u8 = 4;
const G: f32 = 9.80665;
const PI: f32 = core::f32::consts::PI;

/// Everything one step produces.
#[derive(Clone, Copy, Debug, Default, PartialEq)]
pub struct ModeOutputs {
    pub mode: FlightMode,
    pub pos_sp: PositionSetpoint,
    pub att_sp: AttitudeSetpoint,
    pub rate_sp: RateSetpoint,
    pub status: ModeLogicStatus,
}

/// The whole mode logic state (`mode_logic_state_init.m`).
#[derive(Clone, Copy, Debug, PartialEq)]
pub struct ModeLogic {
    // Pilot input
    pub rc_seen: bool,
    pub rc_bad_s: f32,
    /// Roll, pitch, yaw, throttle as received (last good RC).
    pub raw: [f32; 4],
    pub stick1: [f32; 4],
    pub stick2: [f32; 4],
    pub arm_sw: bool,
    pub arm_sw_prev: bool,
    pub arm_sw_low_seen: bool,
    pub req_mode: u8,
    pub req_prev: u8,
    /// Switch positions, mode + 3·(nav − 1) with each 1..3 (1..9); 0 until
    /// RC arrives.
    pub sw_pos: u8,

    // Arming, active mode, failsafe
    pub armed: bool,
    pub mode: u8,
    pub armed_s: f32,
    pub fs_active: bool,
    pub fs_mode: u8,
    pub fs_reason: u8,
    /// `sw_pos` when the failsafe started.
    pub fs_sw: u8,
    pub low_latched: bool,
    pub crit_latched: bool,

    // Battery
    pub batt_seen: bool,
    pub batt_v: f32,
    pub low_s: f32,
    pub crit_s: f32,

    // Land detector
    pub landed: bool,
    pub airborne_once: bool,
    pub land_alt: f32,
    pub land_s: f32,
    pub air_s: f32,
    pub disarm_s: f32,

    // Setpoint generation
    pub psi: f32,
    pub psi_sp: f32,
    pub xy_latched: bool,
    pub hold_xy: [f32; 2],
    pub z_latched: bool,
    pub hold_z: f32,
    pub rtl_phase: u8,
    pub rtl_z: f32,
    pub rtl_s: f32,

    pub hover_est: f32,
    pub nonfinite_count: u32,
}

impl ModeLogic {
    pub fn new(ml: &MlParams) -> Self {
        Self {
            rc_seen: false,
            rc_bad_s: 0.0,
            raw: [0.0; 4],
            stick1: [0.0; 4],
            stick2: [0.0; 4],
            arm_sw: false,
            arm_sw_prev: false,
            arm_sw_low_seen: false,
            req_mode: ANGLE,
            req_prev: ANGLE,
            sw_pos: 0,
            armed: false,
            mode: DISARMED,
            armed_s: 0.0,
            fs_active: false,
            fs_mode: 0,
            fs_reason: 0,
            fs_sw: 0,
            low_latched: false,
            crit_latched: false,
            batt_seen: false,
            batt_v: 0.0,
            low_s: 0.0,
            crit_s: 0.0,
            landed: true,
            airborne_once: false,
            land_alt: 0.0,
            land_s: 0.0,
            air_s: 0.0,
            disarm_s: 0.0,
            psi: 0.0,
            psi_sp: 0.0,
            xy_latched: false,
            hold_xy: [0.0; 2],
            z_latched: false,
            hold_z: 0.0,
            rtl_phase: 0,
            rtl_z: 0.0,
            rtl_s: 0.0,
            hover_est: ml.hover_thrust,
            nonfinite_count: 0,
        }
    }

    /// One step (`mode_logic_step.m`). `demand` is the previous step's
    /// rate-controller output (its thrust feeds the hover-thrust estimate).
    pub fn step(
        &mut self,
        rc: &RcInput,
        vs: &VehicleState,
        batt: &BatteryStatus,
        demand: &TorqueThrustDemand,
        ml: &MlParams,
        dt: f32,
    ) -> ModeOutputs {
        let s = self;

        // Vehicle state
        let q = vs.q_nb;
        let mut p = vs.pos_n;
        let mut v = vs.vel_n;
        let mut a = vs.accel_n;
        let mut w = vs.rate_b;
        let nq = math::qnorm(q);
        let state_ok = q
            .iter()
            .chain(p.iter())
            .chain(v.iter())
            .chain(a.iter())
            .chain(w.iter())
            .all(|x| x.is_finite())
            && nq > 0.5;
        let mut cos_tilt = 1.0f32;
        if state_ok {
            let r = quat_to_dcm([q[0] / nq, q[1] / nq, q[2] / nq, q[3] / nq]);
            s.psi = math::atan2(r[1][0], r[0][0]);
            cos_tilt = r[2][2];
        } else {
            p = [0.0; 3];
            v = p;
            a = p;
            w = p;
        }
        let psi = s.psi;
        let att_ok = state_ok && vs.att_valid;
        let alt_ok = att_ok && vs.alt_valid;
        let vel_ok = att_ok && vs.vel_valid;
        let pos_ok = vel_ok && vs.pos_valid;

        // RC: validity, smoothed sticks, switches
        let used: [f32; 7] = ml.rc_map.map(|c| chan_val(&rc.channels, c));
        let rc_finite = used.iter().all(|x| x.is_finite());
        let rc_ok = rc.valid && !rc.failsafe && rc_finite;
        let mut bad = (rc.valid && !rc_finite) || !state_ok;
        if rc_ok {
            s.rc_bad_s = 0.0;
            s.raw = [
                used[0].max(-1.0).min(1.0),
                used[1].max(-1.0).min(1.0),
                used[2].max(-1.0).min(1.0),
                used[3].max(0.0).min(1.0),
            ];
            if !s.rc_seen {
                s.stick1 = s.raw;
                s.stick2 = s.raw;
                s.rc_seen = true;
            }
            let k = dt / (dt + 1.0 / (2.0 * PI * ml.rc_smooth_hz));
            for (s1, &r) in s.stick1.iter_mut().zip(&s.raw) {
                *s1 += k * (r - *s1);
            }
            for (s2, &s1) in s.stick2.iter_mut().zip(&s.stick1) {
                *s2 += k * (s1 - *s2);
            }
            s.arm_sw = used[4] > 0.5;
            // Mode switch picks a mode_slots entry; a nav switch position
            // whose nav_slots entry isn't 0 overrides it.
            let mode_pos = sw_pos(used[5]);
            let nav_pos = if ml.rc_map[6] > 0 { sw_pos(used[6]) } else { 0 };
            let mut req = slot(&ml.mode_slots, mode_pos);
            if slot(&ml.nav_slots, nav_pos) > 0 {
                req = slot(&ml.nav_slots, nav_pos);
            }
            s.req_mode = req;
            s.sw_pos = (1 + mode_pos + 3 * nav_pos) as u8;
        } else {
            s.rc_bad_s = (s.rc_bad_s + dt).min(1e3);
        }
        let rc_lost = !s.rc_seen || (!rc_ok && s.rc_bad_s >= ml.fs_rc_timeout_s - dt / 2.0);
        let sticks = s.stick2; // held while the RC is bad
        let thr = sticks[3];
        let thr_raw = s.raw[3]; // arming and disarming use the stick as it is
        if !s.arm_sw {
            s.arm_sw_low_seen = true;
        }
        let arm_rise = s.arm_sw && !s.arm_sw_prev;
        s.arm_sw_prev = s.arm_sw;
        if s.req_mode != s.req_prev {
            s.rtl_phase = 0; // a new request restarts RTL
        }

        // Battery
        let volts = batt.voltage_v;
        let batt_ok = batt.valid && volts.is_finite() && volts > 0.0;
        bad = bad || (batt.valid && !volts.is_finite()) || !demand.thrust.is_finite();
        if bad {
            s.nonfinite_count += 1;
        }
        if batt_ok {
            let vc = volts / ml.batt_cells;
            if !s.batt_seen {
                s.batt_v = vc;
                s.batt_seen = true;
            }
            s.batt_v += dt / ml.batt_tau_s * (vc - s.batt_v);
            s.low_s = (s.low_s + dt) * f(s.batt_v < ml.batt_v_low);
            s.crit_s = (s.crit_s + dt) * f(s.batt_v < ml.batt_v_crit);
        } else {
            s.low_s = 0.0;
            s.crit_s = 0.0;
        }
        let batt_low = s.low_s >= ml.batt_time_s - dt / 2.0;
        let batt_crit = s.crit_s >= ml.batt_time_s - dt / 2.0;

        // Arming checks (bits, 0 = ready) and arming
        let req = s.req_mode;
        let req_nav = !((req == ACRO)
            || (req == ANGLE && att_ok)
            || (req == ALT_HOLD && alt_ok)
            || (req == POS_HOLD && pos_ok)
            || (req == AUTOTUNE && att_ok));
        let mut checks = 0u16;
        if !rc_ok {
            checks |= 1;
        }
        if thr_raw > ml.arm_thr_max {
            checks |= 2;
        }
        if !att_ok {
            checks |= 4;
        }
        if !state_ok || cos_tilt < math::cos(ml.arm_tilt_max) {
            checks |= 8;
        }
        if batt_ok && s.batt_v < ml.batt_v_low {
            checks |= 16;
        }
        if req_nav {
            checks |= 32;
        }
        if !s.arm_sw_low_seen {
            checks |= 64;
        }

        if !s.armed {
            if arm_rise && checks == 0 {
                s.arm(p[2], psi);
            }
        } else if rc_ok && !s.arm_sw {
            s.disarm(); // arm switch low: kill, at any time
        }

        // Failsafes (armed): RC loss, battery, geofence; nav loss during RTL
        if s.armed {
            s.armed_s += dt;
            if rc_lost {
                if s.landed {
                    s.disarm();
                } else if s.fs_reason != FS_RC {
                    if pos_ok {
                        s.start_failsafe(RTL, FS_RC);
                    } else {
                        s.start_failsafe(FAILSAFE, FS_RC);
                    }
                }
            }
        }
        if s.armed && !s.landed {
            if batt_crit && !s.crit_latched {
                s.crit_latched = true;
                s.start_failsafe(LAND, FS_BATT);
            }
            if batt_low && !s.low_latched {
                s.low_latched = true;
                if pos_ok && !s.fs_active {
                    s.start_failsafe(RTL, FS_BATT);
                }
            }
            let outside = hypot(p[0], p[1]) > ml.fence_radius || -p[2] > ml.fence_alt;
            if ml.fence_radius > 0.0 && pos_ok && outside && !s.fs_active {
                s.start_failsafe(RTL, FS_FENCE);
            }
            if s.fs_active && s.fs_mode == RTL && !pos_ok {
                s.fs_mode = FAILSAFE;
            }
        }
        if s.fs_active && rc_ok && s.sw_pos != s.fs_sw {
            s.fs_active = false; // the pilot moved a switch
            s.fs_reason = 0;
        }

        // Active mode
        let mut degraded = false;
        let mut eff = DISARMED;
        if s.armed {
            if s.fs_active {
                eff = s.fs_mode;
            } else if req == RTL && s.rtl_phase == 3 {
                eff = LAND; // pilot-selected RTL has arrived: land
            } else {
                (eff, degraded) = degrade(req, att_ok, alt_ok, pos_ok);
            }
            if eff == RTL && s.landed {
                eff = LAND; // no RTL take-offs
            }
        }
        let entering = eff != s.mode;
        if entering && eff == RTL {
            s.rtl_phase = 0;
            s.rtl_s = 0.0;
            s.hold_xy = [p[0], p[1]];
            s.rtl_z = p[2].min(-ml.rtl_alt);
            if hypot(p[0], p[1]) < ml.rtl_direct_radius {
                s.rtl_phase = 3; // already home: land here
                eff = LAND;
                if s.fs_active {
                    s.fs_mode = LAND;
                }
            }
        }
        if eff != s.mode {
            match eff {
                ANGLE => s.psi_sp = psi,
                LAND | FAILSAFE => {
                    s.hold_xy = [p[0], p[1]];
                    s.xy_latched = pos_ok;
                }
                _ => s.xy_latched = false,
            }
            s.z_latched = false;
        }
        s.mode = eff;
        let mut reason = 0u8;
        if s.fs_active {
            reason = s.fs_reason;
        } else if degraded {
            reason = FS_EST;
        }

        // Setpoints for the active mode
        let nan = f32::NAN;
        let mut pos_sp = PositionSetpoint {
            t_us: vs.t_us,
            pos_n: [nan; 3],
            vel_n: [0.0; 3],
            accel_n: [nan; 3],
            yaw_rad: nan,
            yaw_rate: 0.0,
            hover_thrust: nan,
        };
        let mut att_sp = AttitudeSetpoint {
            t_us: vs.t_us,
            q_nb_sp: yaw_quat(psi),
            yaw_rate_ff: 0.0,
            thrust: 0.0,
        };
        let mut rate_sp = RateSetpoint {
            t_us: vs.t_us,
            rate_b_sp: [0.0; 3],
            thrust: 0.0,
        };

        let st = [
            deadband(sticks[0], ml.rc_deadband),
            deadband(sticks[1], ml.rc_deadband),
            deadband(sticks[2], ml.rc_deadband),
        ];
        let collective = thr_curve(thr, ml);
        let mut yaw_rate = ml.yaw_rate_max * expo(st[2], ml.stick_expo);
        if s.landed {
            yaw_rate = 0.0; // no spinning up on the ground
        }
        // Roll/pitch stick as (forward, right) in the heading frame, |.| <= 1
        let mut fr = [st[1], st[0]];
        let mut nfr = math::sqrt(fr[0] * fr[0] + fr[1] * fr[1]);
        if nfr > 1.0 {
            fr = [fr[0] / nfr, fr[1] / nfr];
            nfr = 1.0;
        }
        let (cp, sp_) = (math::cos(psi), math::sin(psi));
        let rpsi_fr = [cp * fr[0] + -sp_ * fr[1], sp_ * fr[0] + cp * fr[1]];
        let mut z_down = 0.0f32; // descent rate commanded (land detector)

        match eff {
            ACRO => {
                let r = [
                    ml.acro_rate_max[0] * expo(st[0], ml.acro_expo[0]),
                    ml.acro_rate_max[1] * expo(st[1], ml.acro_expo[1]),
                    ml.acro_rate_max[2] * expo(st[2], ml.acro_expo[2]),
                ];
                rate_sp.rate_b_sp = [r[0], -r[1], r[2]]; // stick forward = nose down
                rate_sp.thrust = collective;
            }
            ANGLE => {
                if s.landed {
                    s.psi_sp = psi;
                } else {
                    let e = wrap_pi_mod(s.psi_sp + yaw_rate * dt - psi);
                    s.psi_sp = wrap_pi_mod(psi + e.max(-ml.yaw_err_max).min(ml.yaw_err_max));
                }
                // Rotation vector: right = +roll, forward = −pitch.
                let rv = [ml.angle_max * fr[1], ml.angle_max * -fr[0], ml.angle_max * 0.0];
                let ang = math::sqrt(rv[0] * rv[0] + rv[1] * rv[1] + rv[2] * rv[2]);
                let mut qt: Quat = [1.0, 0.0, 0.0, 0.0];
                if ang > 1e-9 {
                    let sh = math::sin(ang / 2.0);
                    qt = [
                        math::cos(ang / 2.0),
                        sh * rv[0] / ang,
                        sh * rv[1] / ang,
                        sh * rv[2] / ang,
                    ];
                }
                att_sp.q_nb_sp = qmul(yaw_quat(s.psi_sp), qt);
                att_sp.yaw_rate_ff = yaw_rate;
                att_sp.thrust = collective;
            }
            ALT_HOLD | POS_HOLD => {
                z_down = s.height_hold(&mut pos_sp, thr, p[2], v[2], ml);
                pos_sp.yaw_rate = yaw_rate;
                if eff == ALT_HOLD {
                    // Stick -> horizontal acceleration; velocity setpoint =
                    // the measured velocity, so the velocity loop adds nothing.
                    if !s.landed && nfr > 0.0 {
                        let k = G * math::tan(nfr * ml.alt_tilt_max);
                        pos_sp.accel_n[0] = k * rpsi_fr[0] / nfr;
                        pos_sp.accel_n[1] = k * rpsi_fr[1] / nfr;
                    } else {
                        pos_sp.accel_n[0] = 0.0;
                        pos_sp.accel_n[1] = 0.0;
                    }
                    if !s.landed && vel_ok {
                        pos_sp.vel_n[0] = v[0];
                        pos_sp.vel_n[1] = v[1];
                    }
                } else if s.landed {
                    s.xy_latched = false;
                } else if nfr > 0.0 {
                    s.xy_latched = false;
                    pos_sp.vel_n[0] = ml.vel_max_xy * rpsi_fr[0];
                    pos_sp.vel_n[1] = ml.vel_max_xy * rpsi_fr[1];
                } else {
                    if !s.xy_latched && hypot(v[0], v[1]) < ml.hold_latch_vel {
                        s.xy_latched = true;
                        s.hold_xy = [p[0], p[1]];
                    }
                    if s.xy_latched {
                        pos_sp.pos_n[0] = s.hold_xy[0];
                        pos_sp.pos_n[1] = s.hold_xy[1];
                        pos_sp.vel_n[0] = nan;
                        pos_sp.vel_n[1] = nan;
                    }
                }
            }
            RTL => {
                if s.rtl_phase == 0 {
                    pos_sp.pos_n = [s.hold_xy[0], s.hold_xy[1], s.rtl_z];
                    if p[2] <= s.rtl_z + 0.5 {
                        s.rtl_phase = 1;
                    }
                } else {
                    pos_sp.pos_n = [0.0, 0.0, s.rtl_z];
                    if s.rtl_phase == 1
                        && hypot(p[0], p[1]) < ml.rtl_arrive_radius
                        && hypot(v[0], v[1]) < ml.rtl_arrive_vel
                    {
                        s.rtl_phase = 2;
                        s.rtl_s = 0.0;
                    } else if s.rtl_phase == 2 {
                        s.rtl_s += dt;
                        if s.rtl_s >= ml.rtl_settle_s - dt / 2.0 {
                            s.rtl_phase = 3;
                            if s.fs_active {
                                s.fs_mode = LAND;
                            }
                        }
                    }
                }
                pos_sp.vel_n = [nan; 3];
            }
            LAND | FAILSAFE => {
                if eff == LAND && s.xy_latched && pos_ok {
                    pos_sp.pos_n[0] = s.hold_xy[0];
                    pos_sp.pos_n[1] = s.hold_xy[1];
                    pos_sp.vel_n[0] = nan;
                    pos_sp.vel_n[1] = nan;
                }
                pos_sp.vel_n[2] = ml.land_speed;
                z_down = ml.land_speed;
            }
            _ => {}
        }
        // Ground contact: the descent has stalled (last step's land timer).
        // A position error at low collective would become a large tilt.
        if z_down > 0.0 && s.land_s >= ml.land_contact_s - dt / 2.0 && vel_ok {
            pos_sp.pos_n[0] = nan;
            pos_sp.pos_n[1] = nan;
            pos_sp.vel_n[0] = v[0];
            pos_sp.vel_n[1] = v[1];
        }

        // Land detector
        let manual = eff == ACRO || eff == ANGLE;
        if s.armed {
            if s.landed {
                let takeoff = (state_ok
                    && (s.land_alt - p[2] > ml.takeoff_climb_m || -v[2] > ml.takeoff_vz))
                    || (manual && collective >= ml.takeoff_thr_frac * ml.hover_thrust);
                if takeoff {
                    s.landed = false;
                    s.airborne_once = true;
                    s.land_s = 0.0;
                    s.air_s = 0.0;
                }
            } else {
                s.air_s += dt;
                let max_w = w[0].abs().max(w[1].abs()).max(w[2].abs());
                let still = v[2].abs() < ml.land_vz_max
                    && hypot(v[0], v[1]) < ml.land_vxy_max
                    && max_w < ml.land_rate_max;
                let cond = if manual {
                    still && collective < ml.land_thr_frac * ml.hover_thrust
                } else {
                    // Descending commanded but not happening: on the ground.
                    still && z_down > 0.1 && v[2] < 0.3 * z_down
                };
                s.land_s = (s.land_s + dt) * f(cond && state_ok);
                if s.land_s >= ml.land_time_s - dt / 2.0 {
                    s.landed = true;
                    s.land_alt = p[2];
                    s.disarm_s = 0.0;
                }
            }
            // Auto-disarm: landed with the throttle low (or an automatic mode)
            let auto_mode = eff == RTL || eff == LAND || eff == FAILSAFE;
            let cond = s.landed && (auto_mode || thr_raw < ml.disarm_thr || !rc_ok);
            s.disarm_s = (s.disarm_s + dt) * f(cond);
            let limit = if s.airborne_once {
                ml.disarm_land_s
            } else {
                ml.disarm_preflight_s
            };
            if s.disarm_s >= limit - dt / 2.0 {
                s.disarm();
                eff = DISARMED;
                s.mode = eff;
                reason = 0;
            }
        }

        // Hover-thrust estimate: the collective that gives zero vertical
        // acceleration.
        let th = demand.thrust;
        if s.armed
            && !s.landed
            && s.land_s <= 0.0
            && s.air_s >= ml.hte_airborne_s - dt / 2.0
            && state_ok
            && th.is_finite()
            && th > 0.02
            && th < 0.95
            && a[2].abs() < ml.hte_acc_max
            && cos_tilt > math::cos(ml.hte_tilt_max)
        {
            let hm = th * cos_tilt * G / (G - a[2]);
            s.hover_est = (s.hover_est + dt / ml.hte_tau_s * (hm - s.hover_est))
                .max(ml.hte_min)
                .min(ml.hte_max);
        }
        if ml.hte_enable > 0.0 {
            pos_sp.hover_thrust = s.hover_est;
        }

        // FlightMode
        let mut flags: u16 = match eff {
            ACRO => 1,
            ANGLE => 3,
            ALT_HOLD | POS_HOLD | RTL | LAND | FAILSAFE => 15,
            _ => 0,
        };
        if s.armed {
            if s.landed {
                flags |= 16; // integrators frozen
            } else if ml.airmode > 0.0 {
                flags |= 32; // airmode
            }
        }
        let mut mode_out = eff;
        if s.armed && !s.fs_active && req == AUTOTUNE {
            mode_out = AUTOTUNE; // flies as eff; autotune keys on this
        }
        let mode = FlightMode {
            t_us: vs.t_us,
            mode: mode_out,
            armed: s.armed,
            flags,
            failsafe_reason: reason,
        };
        s.req_prev = s.req_mode;

        let status = ModeLogicStatus {
            t_us: vs.t_us,
            mode_requested: s.req_mode,
            rc_ok,
            rc_lost,
            arm_checks: checks,
            landed: s.landed,
            batt_v_cell: s.batt_v,
            batt_low,
            batt_crit,
            hover_thrust: s.hover_est,
            xy_hold: s.xy_latched,
            z_hold: s.z_latched,
            rtl_phase: s.rtl_phase,
            sticks,
            nonfinite_count: s.nonfinite_count,
        };
        ModeOutputs {
            mode,
            pos_sp,
            att_sp,
            rate_sp,
            status,
        }
    }

    /// The origin of `N` moved by `d` (home taken on arming): remembered
    /// positions stay where they are on the ground.
    pub fn home_moved(&mut self, d: [f32; 3]) {
        let [n, e, down] = d;
        self.hold_xy = [self.hold_xy[0] - n, self.hold_xy[1] - e];
        self.hold_z -= down;
        self.rtl_z -= down;
        self.land_alt -= down;
    }

    /// ALT_HOLD/POS_HOLD vertical (`heightHold`): throttle mid-band holds
    /// (brake, then latch the height), outside it a climb/descent rate.
    /// Landed: climb only above the band, else press down. Returns the
    /// commanded descent rate (land detector).
    fn height_hold(&mut self, sp: &mut PositionSetpoint, thr: f32, pd: f32, vd: f32, ml: &MlParams) -> f32 {
        let x = thr - 0.5;
        let db = ml.thr_deadband;
        let span = 0.5 - db;
        let mut vz = 0.0f32;
        if x > db {
            vz = -(x - db) / span * ml.vel_max_up;
        } else if x < -db {
            vz = (-x - db) / span * ml.vel_max_down;
        }
        let z_down = vz.max(0.0);
        if self.landed {
            self.z_latched = false;
            sp.vel_n[2] = if x > db { vz } else { ml.vel_max_down };
        } else if x.abs() <= db {
            if !self.z_latched && vd.abs() < ml.hold_latch_vel {
                self.z_latched = true;
                self.hold_z = pd;
            }
            if self.z_latched {
                sp.pos_n[2] = self.hold_z;
                sp.vel_n[2] = f32::NAN;
            } else {
                sp.vel_n[2] = 0.0;
            }
        } else {
            self.z_latched = false;
            sp.vel_n[2] = vz;
        }
        z_down
    }

    fn arm(&mut self, pd: f32, psi: f32) {
        self.armed = true;
        self.armed_s = 0.0;
        self.landed = true;
        self.airborne_once = false;
        self.land_alt = pd;
        self.land_s = 0.0;
        self.air_s = 0.0;
        self.disarm_s = 0.0;
        self.psi_sp = psi;
        self.fs_active = false;
        self.fs_mode = 0;
        self.fs_reason = 0;
        self.low_latched = false;
        self.crit_latched = false;
        self.rtl_phase = 0;
        self.mode = DISARMED;
    }

    fn disarm(&mut self) {
        self.armed = false;
        self.fs_active = false;
        self.fs_mode = 0;
        self.fs_reason = 0;
        self.landed = true;
        self.xy_latched = false;
        self.z_latched = false;
        self.rtl_phase = 0;
        self.arm_sw_low_seen = false; // switch must go low before the next arm
    }

    /// Start a failsafe action, or escalate the running one (LAND/FAILSAFE
    /// outrank RTL). An RC loss always becomes the reason.
    fn start_failsafe(&mut self, m: u8, reason: u8) {
        let sev = |x: u8| (x == RTL) as u8 + 2 * (x == LAND || x == FAILSAFE) as u8;
        if !self.fs_active {
            self.fs_sw = self.sw_pos;
            self.fs_mode = m;
            self.fs_reason = reason;
        } else if sev(m) > sev(self.fs_mode) {
            self.fs_mode = m;
        }
        if reason == FS_RC {
            self.fs_reason = reason;
        }
        self.fs_active = true;
    }
}

/// The requested mode, or the best one below it the estimator supports.
fn degrade(req: u8, att_ok: bool, alt_ok: bool, pos_ok: bool) -> (u8, bool) {
    let mut eff = ANGLE;
    match req {
        ACRO => eff = ACRO,
        POS_HOLD | RTL => {
            if pos_ok {
                eff = req;
            } else if alt_ok {
                eff = ALT_HOLD;
            }
        }
        // AUTOTUNE: the rate-loop test flown in ALT_HOLD
        AUTOTUNE | ALT_HOLD => {
            if alt_ok {
                eff = ALT_HOLD;
            }
        }
        LAND => eff = LAND,
        _ => {}
    }
    let degraded = (req != ACRO && !att_ok)
        || ((req == POS_HOLD || req == RTL) && !pos_ok)
        || ((req == ALT_HOLD || req == AUTOTUNE) && !alt_ok);
    (eff, degraded)
}

/// 3-position switch as a 0-based slot index: 0 low (< −1/3), 1 mid, 2 high (> 1/3).
fn sw_pos(x: f32) -> usize {
    if x < -1.0 / 3.0 {
        0
    } else if x > 1.0 / 3.0 {
        2
    } else {
        1
    }
}

/// Entry `pos` (0..=2, from `sw_pos`) of a switch's slot table. `sw_pos`
/// never returns more than 2; the fallback only keeps this panic-free.
fn slot(slots: &[u8; 3], pos: usize) -> u8 {
    slots.get(pos).copied().unwrap_or(slots[0])
}

/// Channel `idx` (1..16) of the RC input, 0 when not mapped.
fn chan_val(ch: &[f32; 16], idx: u8) -> f32 {
    // idx 0 wraps to usize::MAX, so 0 and > 16 both give None.
    ch.get(usize::from(idx).wrapping_sub(1)).copied().unwrap_or(0.0)
}

/// MATLAB `sign(x)*max(|x| − db, 0)/(1 − db)`.
fn deadband(x: f32, db: f32) -> f32 {
    sign(x) * (x.abs() - db).max(0.0) / (1.0 - db)
}

/// MATLAB `sign`: 0 at 0.
fn sign(x: f32) -> f32 {
    if x > 0.0 {
        1.0
    } else if x < 0.0 {
        -1.0
    } else {
        0.0
    }
}

fn expo(x: f32, e: f32) -> f32 {
    (1.0 - e) * x + e * (x * x * x)
}

/// Manual collective: 0 -> 0, 0.5 -> hover_thrust, 1 -> thr_max.
fn thr_curve(x: f32, ml: &MlParams) -> f32 {
    if x <= 0.5 {
        2.0 * x * ml.hover_thrust
    } else {
        ml.hover_thrust + (2.0 * x - 1.0) * (ml.thr_max - ml.hover_thrust)
    }
}

fn yaw_quat(psi: f32) -> Quat {
    [math::cos(psi / 2.0), 0.0, 0.0, math::sin(psi / 2.0)]
}

/// `mod(a + π, 2π) − π` (MATLAB `mod`: the result has the divisor's sign).
fn wrap_pi_mod(a: f32) -> f32 {
    let two_pi = 2.0 * PI;
    let x = a + PI;
    let m = x - libm::floorf(x / two_pi) * two_pi;
    m - PI
}

/// `libm::hypotf`, but with the FPU's square root for ordinary values. Same
/// result: `libm` also squares in f64, and only scales very large or small
/// inputs first.
fn hypot(x: f32, y: f32) -> f32 {
    let (xd, yd) = (f64::from(x), f64::from(y));
    let sum = (xd * xd + yd * yd) as f32;
    if sum > 1e-30 && sum < 1e30 {
        math::sqrt(sum)
    } else {
        libm::hypotf(x, y)
    }
}

/// Bool as 0/1 (MATLAB `cast(b, 'like', dt)`).
fn f(b: bool) -> f32 {
    if b {
        1.0
    } else {
        0.0
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    /// The mode the switches request, disarmed, for mode/nav switch values.
    fn requested(ml: &MlParams, mode_sw: f32, nav_sw: f32) -> u8 {
        let mut s = ModeLogic::new(ml);
        let mut rc = RcInput {
            valid: true,
            ..Default::default()
        };
        rc.channels[4] = -1.0; // arm switch low
        rc.channels[ml.rc_map[5] as usize - 1] = mode_sw;
        if ml.rc_map[6] > 0 {
            rc.channels[ml.rc_map[6] as usize - 1] = nav_sw;
        }
        let vs = VehicleState {
            q_nb: [1.0, 0.0, 0.0, 0.0],
            ..Default::default()
        };
        let out = s.step(
            &rc,
            &vs,
            &BatteryStatus::default(),
            &TorqueThrustDemand::default(),
            ml,
            ml.dt,
        );
        out.status.mode_requested
    }

    #[test]
    fn nav_switch_overrides_mode_switch() {
        // Justin's layout (test_fsw_mode_logic t05): mode switch low/mid
        // ANGLE, high ACRO; nav low = the mode switch, mid POS_HOLD, high RTL.
        let mut ml = MlParams::DEFAULT;
        ml.mode_slots = [ANGLE, ANGLE, ACRO];
        ml.nav_slots = [0, POS_HOLD, RTL];
        let want = [[ANGLE, ANGLE, ACRO], [POS_HOLD; 3], [RTL; 3]];
        for (i, nav) in [-1.0, 0.0, 1.0].into_iter().enumerate() {
            for (j, mode) in [-1.0, 0.0, 1.0].into_iter().enumerate() {
                assert_eq!(
                    requested(&ml, mode, nav),
                    want[i][j],
                    "nav {nav} mode {mode}"
                );
            }
        }
        // Thresholds at ±1/3.
        assert_eq!(requested(&ml, 0.34, -0.34), ACRO);
        assert_eq!(requested(&ml, -0.34, 0.34), RTL);
        // Nav switch unmapped: its channel does nothing.
        ml.rc_map[6] = 0;
        assert_eq!(requested(&ml, 1.0, 1.0), ACRO);
    }
}
