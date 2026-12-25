//! Home from GPS on arming (ICD-002), on the PC core with the smoke-test
//! plant. The plant starts away from its own origin, so a home that wasn't
//! taken where the vehicle stands shows at once.

use fc_core::control_loop::{ControlLoop, CoreParams, REARM_IN_AIR_US};
use fc_hil::fly::{Plant, STEP_US};
use fc_msgs::control::mode::{DISARMED, LAND, RTL};

/// Arm switch, throttle, nav switch.
type Sticks = (f32, f32, f32);
const OFF: Sticks = (-1.0, 0.0, -1.0);
const ARM: Sticks = (1.0, 0.0, -1.0);
const CLIMB: Sticks = (1.0, 0.8, -1.0);
const HOVER: Sticks = (1.0, 0.5, -1.0);
const GO_HOME: Sticks = (1.0, 0.5, 1.0);

struct Sim {
    plant: Plant,
    core: ControlLoop,
    t_us: u64,
    gps: bool,
    /// Pitch stick, forward positive.
    pitch: f32,
}

impl Sim {
    fn new(every_arm: bool) -> Self {
        let mut p = CoreParams::hil_quad_x_7in();
        p.est.home_source = 0;
        p.est.home_every_arm = every_arm;
        // Nothing may depend on these.
        (p.est.home_lat_rad, p.est.home_lon_rad, p.est.home_alt_m) = (0.0, 0.0, 0.0);
        let mut plant = Plant::new();
        plant.pos_n = [30.0, -20.0, 0.0];
        Self {
            plant,
            core: ControlLoop::with_params(p).unwrap(),
            t_us: 0,
            gps: true,
            pitch: 0.0,
        }
    }

    fn run(&mut self, seconds: f64, (arm, thr, nav): Sticks) {
        for _ in 0..(seconds * 1e3) as u32 {
            let mut i = self.plant.sense();
            i.rc.channels = [0.0; 16];
            i.rc.channels[1] = self.pitch;
            i.rc.channels[3] = thr;
            i.rc.channels[4] = arm;
            i.rc.channels[6] = nav;
            i.gps.valid &= self.gps;
            let c = &mut self.core.inputs;
            (c.mag, c.baro, c.gps, c.rc, c.battery) = (i.mag, i.baro, i.gps, i.rc, i.battery);
            self.t_us = i.imu.t_us;
            let (cmd, _) = self.core.step(&i.imu, |_| {});
            self.plant.advance(&cmd);
        }
    }

    /// Pick the disarmed vehicle up and put it somewhere else.
    fn carry(&mut self, to: [f64; 2]) {
        assert!(!self.armed());
        self.gps = false;
        self.run(3.0, OFF);
        self.plant.pos_n = [to[0], to[1], 0.0];
        self.plant.vel_n = [0.0; 3];
        self.gps = true;
        self.run(10.0, OFF);
    }

    fn armed(&self) -> bool {
        self.core.outputs().mode.armed
    }

    /// Home in the plant's coordinates (true position minus the estimate).
    fn home(&self) -> [f64; 3] {
        let p = self.core.outputs().state.pos_n.map(f64::from);
        std::array::from_fn(|i| self.plant.pos_n[i] - p[i])
    }

    #[track_caller]
    fn home_is(&self, want: [f64; 3], tol: f64) {
        let h = self.home();
        for i in 0..3 {
            assert!((h[i] - want[i]).abs() < tol, "home {h:?}, expected {want:?}");
        }
    }

    /// The published home is the same place as the origin of `pos_n`.
    #[track_caller]
    fn published_home_is(&self, [n, e]: [f64; 2]) {
        const R: f64 = 6.371e6; // the plant's round earth
        let sim = CoreParams::hil_quad_x_7in().est;
        let h = self.core.outputs().home;
        assert!(h.valid);
        let dn = (h.lat_rad - sim.home_lat_rad) * R - n;
        let de = (h.lon_rad - sim.home_lon_rad) * R * sim.home_lat_rad.cos() - e;
        assert!(dn.abs() < 1.0 && de.abs() < 1.0, "{dn} {de}");
        assert!((h.alt_m - sim.home_alt_m).abs() < 1.5, "{}", h.alt_m);
    }
}

#[test]
fn rtl_returns_to_where_it_was_armed() {
    let mut s = Sim::new(true);
    s.run(10.0, OFF);
    s.carry([-40.0, 55.0]);
    s.run(1.0, ARM);
    assert!(s.armed());
    s.home_is([-40.0, 55.0, 0.0], 1.0);
    s.published_home_is([-40.0, 55.0]);
    s.run(3.0, CLIMB);
    s.pitch = 0.6;
    s.run(3.0, HOVER);
    s.pitch = 0.0;
    let off = s.plant.pos_n[0] + 40.0;
    assert!(off > 5.0, "only {off} m away");
    s.run(0.1, GO_HOME);
    assert_eq!(s.core.outputs().mode.mode, RTL);
    s.run(45.0, GO_HOME);
    assert_eq!(s.core.outputs().mode.mode, DISARMED);
    let d = (s.plant.pos_n[0] + 40.0).hypot(s.plant.pos_n[1] - 55.0);
    assert!(d < 1.5, "landed {d} m from home");
}

#[test]
fn every_arm_moves_home_and_first_arm_keeps_it() {
    for (every_arm, second) in [(true, [60.0, 10.0]), (false, [30.0, -20.0])] {
        let mut s = Sim::new(every_arm);
        s.run(10.0, OFF);
        s.run(1.0, ARM);
        s.home_is([30.0, -20.0, 0.0], 1.0);
        s.run(1.0, OFF);
        s.carry([60.0, 10.0]);
        // Being carried around doesn't move home; arming does.
        s.home_is([30.0, -20.0, 0.0], 1.0);
        s.run(1.0, ARM);
        assert!(s.armed());
        s.home_is([second[0], second[1], 0.0], 1.0);
        s.published_home_is(second);
    }
}

/// Baro drift between power-up and arming, both ways: height starts at 0 and
/// the shift isn't mistaken for a takeoff.
#[test]
fn height_is_zero_at_arming() {
    for drift in [-5.0, 5.0] {
        let mut s = Sim::new(true);
        s.run(10.0, OFF);
        // The air pressure changes: to the baro, a different height.
        s.plant.baro_bias_m = drift;
        s.run(20.0, OFF);
        assert!((f64::from(s.core.outputs().state.pos_n[2]) + drift).abs() < 0.5);
        s.run(2.0, ARM);
        let o = s.core.outputs();
        assert!(o.mode.armed && o.ml_status.landed);
        assert!(o.state.pos_n[2].abs() < 0.5, "{}", o.state.pos_n[2]);
    }
}

#[test]
fn a_rearm_in_the_air_keeps_home() {
    let mut s = Sim::new(true);
    s.run(10.0, OFF);
    s.run(1.0, ARM);
    s.run(5.0, CLIMB);
    s.run(1.0, HOVER);
    let height = s.plant.altitude();
    assert!(height > 5.0);
    s.run(0.1, OFF);
    assert!(!s.armed());
    s.run(0.3, ARM);
    assert!(s.armed() && s.plant.altitude() > 2.0);
    s.home_is([30.0, -20.0, 0.0], 1.5);
    // On the ground later it is a new flight.
    s.run(20.0, OFF);
    assert!(s.plant.altitude() < 0.1);
    assert!(s.t_us > REARM_IN_AIR_US && STEP_US == 1_000);
    s.carry([0.0, 0.0]);
    s.run(1.0, ARM);
    s.home_is([0.0, 0.0, 0.0], 1.0);
}

/// Armed without GPS: home comes with the first good fix, on the ground
/// below, and height doesn't jump against the ground.
#[test]
fn a_late_fix_gives_home_in_flight() {
    let mut s = Sim::new(true);
    s.gps = false;
    s.run(10.0, OFF);
    s.run(1.0, ARM);
    assert!(s.armed() && !s.core.outputs().home.valid);
    s.run(4.0, CLIMB);
    s.run(1.0, HOVER);
    s.gps = true;
    s.run(1.0, HOVER);
    let up = s.plant.altitude();
    assert!(up > 3.0 && s.core.outputs().state.pos_valid);
    assert!((f64::from(s.core.outputs().state.pos_n[2]) + up).abs() < 1.0);
    s.published_home_is([30.0, -20.0]);
    s.run(0.1, GO_HOME);
    assert!(matches!(s.core.outputs().mode.mode, RTL | LAND));
}

/// With a fixed home (HIL, vectors) arming changes nothing.
#[test]
fn a_fixed_home_stays() {
    let p = CoreParams::hil_quad_x_7in();
    let mut s = Sim::new(true);
    s.core = ControlLoop::with_params(p).unwrap();
    s.run(10.0, OFF);
    s.run(1.0, ARM);
    assert!(s.armed());
    s.home_is([0.0, 0.0, 0.0], 1.0);
    let h = s.core.outputs().home;
    assert_eq!((h.lat_rad, h.lon_rad), (p.est.home_lat_rad, p.est.home_lon_rad));
}
