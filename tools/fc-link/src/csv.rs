//! One CSV row per message. Column names are the ICD field names; vectors
//! become `<name>_x`, `_y`, `_z` (or `_0`..`_15` for RC channels). The first
//! column, `pc_s`, is when the PC received the frame, in seconds since the
//! recording started; `t_us` is the board's sample time.

use fc_msgs::{
    ActuatorCommand, AllocationStatus, AttCtrlStatus, BaroSample, BatteryStatus, BenchStatus,
    FlightMode, GpsFix, HilStatus, HomePosition, ImuSample, LinkStatus, LoopStatus, MagSample,
    ModeLogicStatus, PosCtrlStatus, RateCtrlStatus, RcInput, VehicleState,
};
use std::fmt::Write;

pub trait CsvRow {
    /// File name, without the directory.
    const FILE: &'static str;
    /// Header line, without the leading `pc_s` column or the newline.
    fn header() -> String;
    /// Values in header order, without `pc_s` or the newline.
    fn row(&self, out: &mut String);
}

fn vec3(name: &str) -> String {
    format!("{name}_x,{name}_y,{name}_z")
}

fn push3(out: &mut String, v: &[f32; 3]) {
    write!(out, ",{},{},{}", v[0], v[1], v[2]).unwrap();
}

impl CsvRow for ImuSample {
    const FILE: &'static str = "imu.csv";
    fn header() -> String {
        format!(
            "t_us,{},{},{},temp_c,clip_count,valid,instance",
            vec3("gyro_b"),
            vec3("accel_b"),
            vec3("gyro_raw_b")
        )
    }
    fn row(&self, out: &mut String) {
        write!(out, "{}", self.t_us).unwrap();
        push3(out, &self.gyro_b);
        push3(out, &self.accel_b);
        push3(out, &self.gyro_raw_b);
        write!(
            out,
            ",{},{},{},{}",
            self.temp_c, self.clip_count, self.valid as u8, self.instance
        )
        .unwrap();
    }
}

impl CsvRow for MagSample {
    const FILE: &'static str = "mag.csv";
    fn header() -> String {
        format!("t_us,{},valid,instance", vec3("field_b"))
    }
    fn row(&self, out: &mut String) {
        write!(out, "{}", self.t_us).unwrap();
        push3(out, &self.field_b);
        write!(out, ",{},{}", self.valid as u8, self.instance).unwrap();
    }
}

impl CsvRow for BaroSample {
    const FILE: &'static str = "baro.csv";
    fn header() -> String {
        "t_us,pressure_pa,temp_c,valid".into()
    }
    fn row(&self, out: &mut String) {
        write!(
            out,
            "{},{},{},{}",
            self.t_us, self.pressure_pa, self.temp_c, self.valid as u8
        )
        .unwrap();
    }
}

impl CsvRow for GpsFix {
    const FILE: &'static str = "gps.csv";
    fn header() -> String {
        format!(
            "t_us,lat_rad,lon_rad,alt_m,{},h_acc_m,v_acc_m,s_acc_mps,num_sats,fix_type,valid",
            vec3("vel_n")
        )
    }
    fn row(&self, out: &mut String) {
        // f64 printed in full: lat/lon need all ~16 digits.
        write!(
            out,
            "{},{},{},{}",
            self.t_us, self.lat_rad, self.lon_rad, self.alt_m
        )
        .unwrap();
        push3(out, &self.vel_n);
        write!(
            out,
            ",{},{},{},{},{},{}",
            self.h_acc_m,
            self.v_acc_m,
            self.s_acc_mps,
            self.num_sats,
            self.fix_type,
            self.valid as u8
        )
        .unwrap();
    }
}

impl CsvRow for RcInput {
    const FILE: &'static str = "rc.csv";
    fn header() -> String {
        let ch: Vec<String> = (0..16).map(|i| format!("ch_{i}")).collect();
        format!("t_us,{},rssi,failsafe,valid", ch.join(","))
    }
    fn row(&self, out: &mut String) {
        write!(out, "{}", self.t_us).unwrap();
        for c in &self.channels {
            write!(out, ",{c}").unwrap();
        }
        write!(
            out,
            ",{},{},{}",
            self.rssi, self.failsafe as u8, self.valid as u8
        )
        .unwrap();
    }
}

impl CsvRow for BatteryStatus {
    const FILE: &'static str = "battery.csv";
    fn header() -> String {
        "t_us,voltage_v,current_a,valid".into()
    }
    fn row(&self, out: &mut String) {
        write!(
            out,
            "{},{},{},{}",
            self.t_us, self.voltage_v, self.current_a, self.valid as u8
        )
        .unwrap();
    }
}

impl CsvRow for LinkStatus {
    const FILE: &'static str = "link_status.csv";
    fn header() -> String {
        "t_us,frames_sent,imu_missed,tx_errors,actuator_missed,bytes_sent".into()
    }
    fn row(&self, out: &mut String) {
        write!(
            out,
            "{},{},{},{},{},{}",
            self.t_us,
            self.frames_sent,
            self.imu_missed,
            self.tx_errors,
            self.actuator_missed,
            self.bytes_sent
        )
        .unwrap();
    }
}

impl CsvRow for LoopStatus {
    const FILE: &'static str = "loop_status.csv";
    fn header() -> String {
        "t_us,steps,missed,overruns,imu_timeouts,dt_rejects,rate_hz,step_mean_us,step_max_us,\
latency_max_us,run_step_max_us,stage_max_us_est,stage_max_us_mode,stage_max_us_pos,\
stage_max_us_att,stage_max_us_rate,stage_max_us_alloc"
            .into()
    }
    fn row(&self, out: &mut String) {
        write!(
            out,
            "{},{},{},{},{},{},{},{},{},{},{}",
            self.t_us,
            self.steps,
            self.missed,
            self.overruns,
            self.imu_timeouts,
            self.dt_rejects,
            self.rate_hz,
            self.step_mean_us,
            self.step_max_us,
            self.latency_max_us,
            self.run_step_max_us
        )
        .unwrap();
        for v in self.stage_max_us {
            write!(out, ",{v}").unwrap();
        }
    }
}

impl CsvRow for ActuatorCommand {
    const FILE: &'static str = "actuator.csv";
    fn header() -> String {
        let motors: Vec<String> = (0..8).map(|i| format!("motor_{i}")).collect();
        format!("t_us,{},num_motors,armed", motors.join(","))
    }
    fn row(&self, out: &mut String) {
        write!(out, "{}", self.t_us).unwrap();
        for m in self.motor {
            write!(out, ",{m}").unwrap();
        }
        write!(out, ",{},{}", self.num_motors, self.armed as u8).unwrap();
    }
}

impl CsvRow for BenchStatus {
    const FILE: &'static str = "bench.csv";
    fn header() -> String {
        "t_us,state,props_off_ack,rc_ok,arm_switch,throttle,passthrough,test_motor,test_value,\
test_left_ms,last_event,events"
            .into()
    }
    fn row(&self, out: &mut String) {
        // State and event by name, so the CSV reads without the ICD.
        let state = self
            .state()
            .map_or_else(|| self.state.to_string(), |s| format!("{s:?}"));
        let event = self
            .event()
            .map_or_else(|| self.last_event.to_string(), |e| format!("{e:?}"));
        write!(
            out,
            "{},{state},{},{},{},{},{},{},{},{},{event},{}",
            self.t_us,
            self.props_off_ack as u8,
            self.rc_ok as u8,
            self.arm_switch as u8,
            self.throttle,
            self.passthrough,
            self.test_motor,
            self.test_value,
            self.test_left_ms,
            self.events
        )
        .unwrap();
    }
}

/// HIL session state (M6, ICD-007 "HIL"), from `hil` builds only.
impl CsvRow for HilStatus {
    const FILE: &'static str = "hil_status.csv";
    fn header() -> String {
        "t_us,running,sim_t_us,imu_frames,other_frames,bad_frames,dropped,timeouts,\
in_to_cmd_mean_us,in_to_cmd_max_us"
            .into()
    }
    fn row(&self, out: &mut String) {
        write!(
            out,
            "{},{},{},{},{},{},{},{},{},{}",
            self.t_us,
            self.running as u8,
            self.sim_t_us,
            self.imu_frames,
            self.other_frames,
            self.bad_frames,
            self.dropped,
            self.timeouts,
            self.in_to_cmd_mean_us,
            self.in_to_cmd_max_us
        )
        .unwrap();
    }
}

// Flight-core telemetry (FW-3 WP8). Column names are the ICD-002/003 field
// names, as in the Simulink buses and the test vectors.

fn pushb(out: &mut String, v: &[bool]) {
    for b in v {
        write!(out, ",{}", *b as u8).unwrap();
    }
}

/// ZYX Euler angles in degrees from `q_nb` (w, x, y, z), for reading a
/// bench run without converting.
pub fn euler_deg(q: &[f32; 4]) -> [f64; 3] {
    let [w, x, y, z] = q.map(f64::from);
    let roll = (2.0 * (w * x + y * z)).atan2(1.0 - 2.0 * (x * x + y * y));
    let pitch = (2.0 * (w * y - z * x)).clamp(-1.0, 1.0).asin();
    let yaw = (2.0 * (w * z + x * y)).atan2(1.0 - 2.0 * (y * y + z * z));
    [roll.to_degrees(), pitch.to_degrees(), yaw.to_degrees()]
}

impl CsvRow for VehicleState {
    const FILE: &'static str = "state.csv";
    fn header() -> String {
        format!(
            "t_us,q_nb_w,q_nb_x,q_nb_y,q_nb_z,{},{},{},{},{},{},att_valid,vel_valid,pos_valid,\
alt_valid,att_std_rad,{},on_ground,roll_deg,pitch_deg,yaw_deg",
            vec3("rate_b"),
            vec3("ang_accel_b"),
            vec3("accel_n"),
            vec3("vel_n"),
            vec3("pos_n"),
            vec3("gyro_bias_b"),
            vec3("pos_std_m"),
        )
    }
    fn row(&self, out: &mut String) {
        write!(out, "{}", self.t_us).unwrap();
        for v in self.q_nb {
            write!(out, ",{v}").unwrap();
        }
        push3(out, &self.rate_b);
        push3(out, &self.ang_accel_b);
        push3(out, &self.accel_n);
        push3(out, &self.vel_n);
        push3(out, &self.pos_n);
        push3(out, &self.gyro_bias_b);
        pushb(
            out,
            &[
                self.att_valid,
                self.vel_valid,
                self.pos_valid,
                self.alt_valid,
            ],
        );
        write!(out, ",{}", self.att_std_rad).unwrap();
        push3(out, &self.pos_std_m);
        let e = euler_deg(&self.q_nb);
        write!(
            out,
            ",{},{:.3},{:.3},{:.3}",
            self.on_ground as u8, e[0], e[1], e[2]
        )
        .unwrap();
    }
}

impl CsvRow for HomePosition {
    const FILE: &'static str = "home.csv";
    fn header() -> String {
        "t_us,lat_rad,lon_rad,alt_m,valid".into()
    }
    fn row(&self, out: &mut String) {
        write!(
            out,
            "{},{},{},{},{}",
            self.t_us, self.lat_rad, self.lon_rad, self.alt_m, self.valid as u8
        )
        .unwrap();
    }
}

impl CsvRow for FlightMode {
    const FILE: &'static str = "mode.csv";
    fn header() -> String {
        "t_us,mode,armed,flags,failsafe_reason".into()
    }
    fn row(&self, out: &mut String) {
        write!(
            out,
            "{},{},{},{},{}",
            self.t_us, self.mode, self.armed as u8, self.flags, self.failsafe_reason
        )
        .unwrap();
    }
}

impl CsvRow for ModeLogicStatus {
    const FILE: &'static str = "mode_logic.csv";
    fn header() -> String {
        "t_us,mode_requested,rc_ok,rc_lost,arm_checks,landed,batt_v_cell,batt_low,batt_crit,\
hover_thrust,xy_hold,z_hold,rtl_phase,sticks_0,sticks_1,sticks_2,sticks_3,nonfinite_count"
            .into()
    }
    fn row(&self, out: &mut String) {
        write!(
            out,
            "{},{},{},{},{},{},{},{},{},{},{},{},{}",
            self.t_us,
            self.mode_requested,
            self.rc_ok as u8,
            self.rc_lost as u8,
            self.arm_checks,
            self.landed as u8,
            self.batt_v_cell,
            self.batt_low as u8,
            self.batt_crit as u8,
            self.hover_thrust,
            self.xy_hold as u8,
            self.z_hold as u8,
            self.rtl_phase
        )
        .unwrap();
        for v in self.sticks {
            write!(out, ",{v}").unwrap();
        }
        write!(out, ",{}", self.nonfinite_count).unwrap();
    }
}

impl CsvRow for RateCtrlStatus {
    const FILE: &'static str = "rate_ctrl.csv";
    fn header() -> String {
        format!(
            "t_us,{},{},{},{},{},{},active,nonfinite_count",
            vec3("p"),
            vec3("i"),
            vec3("d"),
            vec3("ff"),
            vec3("frozen"),
            vec3("clamped")
        )
    }
    fn row(&self, out: &mut String) {
        write!(out, "{}", self.t_us).unwrap();
        push3(out, &self.p);
        push3(out, &self.i);
        push3(out, &self.d);
        push3(out, &self.ff);
        pushb(out, &self.frozen);
        pushb(out, &self.clamped);
        write!(out, ",{},{}", self.active as u8, self.nonfinite_count).unwrap();
    }
}

impl CsvRow for AttCtrlStatus {
    const FILE: &'static str = "att_ctrl.csv";
    fn header() -> String {
        format!(
            "t_us,{},{},active,nonfinite_count",
            vec3("err_b"),
            vec3("limited")
        )
    }
    fn row(&self, out: &mut String) {
        write!(out, "{}", self.t_us).unwrap();
        push3(out, &self.err_b);
        pushb(out, &self.limited);
        write!(out, ",{},{}", self.active as u8, self.nonfinite_count).unwrap();
    }
}

impl CsvRow for PosCtrlStatus {
    const FILE: &'static str = "pos_ctrl.csv";
    fn header() -> String {
        format!(
            "t_us,{},{},{},{},{},{},{},{},tilt_rad,active,nonfinite_count",
            vec3("vel_sp"),
            vec3("acc_sp"),
            vec3("integ"),
            vec3("pos_ctrl"),
            vec3("vel_limited"),
            vec3("acc_limited"),
            vec3("frozen"),
            vec3("degraded")
        )
    }
    fn row(&self, out: &mut String) {
        write!(out, "{}", self.t_us).unwrap();
        push3(out, &self.vel_sp);
        push3(out, &self.acc_sp);
        push3(out, &self.integ);
        pushb(out, &self.pos_ctrl);
        pushb(out, &self.vel_limited);
        pushb(out, &self.acc_limited);
        pushb(out, &self.frozen);
        pushb(out, &self.degraded);
        write!(
            out,
            ",{},{},{}",
            self.tilt_rad, self.active as u8, self.nonfinite_count
        )
        .unwrap();
    }
}

impl CsvRow for AllocationStatus {
    const FILE: &'static str = "alloc_status.csv";
    fn header() -> String {
        "t_us,saturated_roll,saturated_pitch,saturated_yaw,saturated_thrust".into()
    }
    fn row(&self, out: &mut String) {
        write!(out, "{}", self.t_us).unwrap();
        pushb(out, &self.saturated);
    }
}
