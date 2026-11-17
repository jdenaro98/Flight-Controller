//! One CSV row per message. Column names are the ICD field names; vectors
//! become `<name>_x`, `_y`, `_z` (or `_0`..`_15` for RC channels). The first
//! column, `pc_s`, is when the PC received the frame, in seconds since the
//! recording started; `t_us` is the board's sample time.

use fc_msgs::{
    ActuatorCommand, BaroSample, BatteryStatus, BenchStatus, GpsFix, ImuSample, LinkStatus,
    LoopStatus, MagSample, RcInput,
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
