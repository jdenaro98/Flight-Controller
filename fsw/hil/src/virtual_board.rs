//! A board in software: the same flight core and bench gate behind the same
//! frames as the `hil` firmware (`boards/nucleo-f767zi`: `uplink.rs`,
//! `hil.rs`, `control.rs`, `main.rs::link`). It checks everything on the PC
//! side, and Simulink's HIL variant can be brought up on it (port `virtual`)
//! before a board is connected. It says nothing about the target: no
//! scheduling, no UART, no Cortex-M7 arithmetic.

use crate::port::Port;
use fc_core::bench::{BenchArming, BenchConfig, LinkCommand};
use fc_core::control_loop::{ControlLoop, CoreParams};
use fc_core::param_server::{ack, ParamServer, ServerConfig, Todo};
use fc_core::telemetry::Telemetry;
use fc_frame::{Deframer, Frame, MAX_WIRE_LEN, UPLINK_WIRE_LEN};
use fc_msgs::{
    ActuatorCommand, BaroSample, BatteryStatus, GpsFix, HilControl, HilStatus, ImuSample,
    LinkStatus, MagSample, Message, ParamCommand, ParamRequest, ParamResult, ParamWrite,
    PropsOffAck, RcInput,
};
use fc_params::store::Loaded;
use fc_params::table::Limits;
use fc_params::VehicleParams;
use std::collections::VecDeque;
use std::time::{Duration, Instant};

/// Same as the firmware's `hil::HIL_TIMEOUT`.
pub const HIL_TIMEOUT: Duration = Duration::from_millis(500);
/// How long an empty read blocks.
const IDLE: Duration = Duration::from_millis(1);

pub struct VirtualBoard {
    boot: Instant,
    deframer: Deframer<{ UPLINK_WIRE_LEN - 1 }>,
    params: ParamServer,
    core: ControlLoop,
    gate: BenchArming,
    telemetry: Telemetry,
    status: HilStatus,
    link: LinkStatus,
    last_sample: Instant,
    timed_out: bool,
    next_status: Instant,
    out: VecDeque<u8>,
}

impl VirtualBoard {
    pub fn new() -> Self {
        let now = Instant::now();
        let p = VehicleParams {
            core: CoreParams::hil_quad_x_7in(),
            ..Default::default()
        };
        // As the firmware's `params.rs` in a `hil` build.
        let cfg = ServerConfig {
            limits: Limits {
                outputs: fc_params::alloc::MAX_MOTORS as u8,
                fixed_home: true,
            },
            storage: false,
            no_reboot: true,
        };
        let params = ParamServer::new(cfg, p, p, Loaded::default());
        let (core, gate) = boot_state(&p);
        Self {
            boot: now,
            deframer: Deframer::new(),
            params,
            core,
            gate,
            telemetry: Telemetry::new(),
            status: HilStatus::default(),
            link: LinkStatus::default(),
            last_sample: now,
            timed_out: false,
            next_status: now,
            out: VecDeque::new(),
        }
    }

    fn send<M: Message>(&mut self, m: &M) {
        let mut buf = [0u8; MAX_WIRE_LEN];
        let n = fc_frame::encode(m, &mut buf).expect("message fits a frame");
        self.out.extend(&buf[..n]);
        self.link.frames_sent += 1;
        self.link.bytes_sent += n as u32;
    }

    fn frame(&mut self, f: &Frame<'_>) {
        let ok = match f.id {
            HilControl::ID => f
                .parse::<HilControl>()
                .ok()
                .filter(|c| c.is_valid())
                .map(|c| {
                    self.control(c.command == HilControl::START);
                }),
            PropsOffAck::ID => f
                .parse::<PropsOffAck>()
                .ok()
                .filter(|a| a.is_valid())
                .map(|_| {
                    self.gate
                        .link(LinkCommand::PropsOffAck, self.status.sim_t_us);
                }),
            ImuSample::ID => f.parse().ok().map(|m| self.imu(&m)),
            MagSample::ID => f
                .parse()
                .ok()
                .map(|m| self.other(|b| b.core.inputs.mag = m)),
            BaroSample::ID => f
                .parse()
                .ok()
                .map(|m| self.other(|b| b.core.inputs.baro = m)),
            GpsFix::ID => f
                .parse()
                .ok()
                .map(|m| self.other(|b| b.core.inputs.gps = m)),
            RcInput::ID => f.parse().ok().map(|m| self.other(|b| b.core.inputs.rc = m)),
            BatteryStatus::ID => f
                .parse()
                .ok()
                .map(|m| self.other(|b| b.core.inputs.battery = m)),
            ParamRequest::ID => f.parse().ok().map(|r| self.param_read(&r)),
            ParamWrite::ID => f.parse().ok().map(|w| {
                let a = self.params.write(&w);
                self.send(&a);
            }),
            ParamCommand::ID => f.parse().ok().map(|c| self.param_command(&c)),
            _ => None,
        };
        if ok.is_none() {
            self.status.bad_frames += 1;
        }
    }

    fn param_read(&mut self, r: &ParamRequest) {
        let range = r.first..r.first.saturating_add(r.count);
        match r.what {
            ParamRequest::STATUS => self.param_status(),
            ParamRequest::INFO => {
                for i in range.map_while(|i| self.params.info(i)).collect::<Vec<_>>() {
                    self.send(&i);
                }
            }
            ParamRequest::VALUES => {
                let all: Vec<_> = range
                    .flat_map(|i| (0..=u8::MAX).map(move |e| (i, e)))
                    .filter_map(|(i, e)| self.params.value(i, e))
                    .collect();
                for v in all {
                    self.send(&v);
                }
            }
            _ => {}
        }
    }

    fn param_status(&mut self) {
        let s = self.params.status(self.boot.elapsed().as_micros() as u64);
        self.send(&s);
    }

    fn param_command(&mut self, c: &ParamCommand) {
        let armed = self.gate.armed() || self.core.outputs().mode.armed;
        let a = match self.params.command(c, armed) {
            Err(refusal) => refusal,
            Ok(todo) => {
                if todo == Todo::Apply {
                    self.params.applied();
                    self.reset_core();
                }
                ack(c.op, ParamResult::Ok)
            }
        };
        self.send(&a);
        self.param_status();
    }

    fn reset_core(&mut self) {
        (self.core, self.gate) = boot_state(&self.params.in_use());
        self.telemetry = Telemetry::new();
    }

    fn control(&mut self, start: bool) {
        self.reset_core();
        if start {
            self.status = HilStatus {
                running: true,
                ..Default::default()
            };
            self.last_sample = Instant::now();
            self.timed_out = false;
        } else {
            self.status.running = false;
            self.motors_off();
        }
        self.next_status = Instant::now();
    }

    fn motors_off(&mut self) {
        let off =
            ActuatorCommand::disarmed(self.status.sim_t_us, self.core.params().alloc.num_motors);
        self.send(&off);
    }

    fn other(&mut self, set: impl FnOnce(&mut Self)) {
        if self.status.running {
            self.status.other_frames += 1;
            set(self);
        } else {
            self.status.dropped += 1;
        }
    }

    fn imu(&mut self, imu: &ImuSample) {
        if !self.status.running {
            self.status.dropped += 1;
            return;
        }
        self.status.imu_frames += 1;
        self.status.sim_t_us = imu.t_us;
        self.last_sample = Instant::now();
        self.timed_out = false;
        let (core_cmd, info) = self.core.step(imu, |_| {});
        let rc = self.core.inputs.rc;
        let cmd = self
            .gate
            .step_with_core(imu.t_us, Some(&rc), false, &core_cmd);
        self.send(&cmd);
        if self.gate.take_event().is_some() {
            let s = self.gate.status(imu.t_us);
            self.send(&s);
        }
        let out = *self.core.outputs();
        let due = self.telemetry.due(info.step, imu.t_us, &out);
        if due.state {
            self.send(&out.state);
        }
        if due.mode {
            self.send(&out.mode);
            self.send(&out.ml_status);
        }
        if due.home {
            self.send(&out.home);
        }
        if due.statuses {
            self.send(&out.rate_status);
            self.send(&out.att_status);
            self.send(&out.pos_status);
            self.send(&out.alloc_status);
        }
    }

    /// What the firmware does on board time.
    fn tick(&mut self) {
        let now = Instant::now();
        if self.status.running && !self.timed_out && now - self.last_sample >= HIL_TIMEOUT {
            self.timed_out = true;
            self.status.timeouts += 1;
            let sim = self.status.sim_t_us;
            let _ = self.core.imu_timeout(sim);
            let off = self.gate.imu_timeout(sim);
            self.send(&off);
        }
        if now >= self.next_status {
            self.next_status = now + Duration::from_secs(1);
            let t_us = (now - self.boot).as_micros() as u64;
            self.status.t_us = t_us;
            let status = self.status;
            self.send(&status);
            self.link.t_us = t_us;
            let link = self.link;
            self.send(&link);
        }
    }
}

impl Default for VirtualBoard {
    fn default() -> Self {
        Self::new()
    }
}

fn boot_state(p: &VehicleParams) -> (ControlLoop, BenchArming) {
    let p = p.core;
    let gate = BenchArming::new(BenchConfig::new(&p.ml.rc_map, p.alloc.num_motors));
    (
        ControlLoop::with_params(p).expect("checked before it was applied"),
        gate,
    )
}

impl Port for VirtualBoard {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        self.tick();
        if self.out.is_empty() {
            std::thread::sleep(IDLE);
        }
        let n = self.out.len().min(buf.len());
        for (b, v) in buf.iter_mut().zip(self.out.drain(..n)) {
            *b = v;
        }
        Ok(n)
    }

    fn write_all(&mut self, bytes: &[u8]) -> std::io::Result<()> {
        self.tick();
        // The deframer lends its buffer to the frame, so it can't stay in
        // `self` while the frame is handled.
        let mut deframer = std::mem::take(&mut self.deframer);
        for &b in bytes {
            match deframer.push(b) {
                None => {}
                Some(Ok(f)) => self.frame(&f),
                Some(Err(_)) => self.status.bad_frames += 1,
            }
        }
        self.deframer = deframer;
        Ok(())
    }
}
