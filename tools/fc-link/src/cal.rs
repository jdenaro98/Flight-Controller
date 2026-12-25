//! `fc-link cal`: find the sensor calibration and store it on the board (M7).
//!
//! The board sends its usual messages; everything else happens here
//! (`fc-calib`). Nothing on the board changes before a calibration has
//! succeeded, so stopping with Ctrl-C is always safe.

use crate::param;
use crate::Result;
use clap::Subcommand;
use fc_calib::fit::accel::{level_trim, AccelError, Rest, SixSides};
use fc_calib::fit::mag::{MagError, MagFit, CELLS, CELLS_NEEDED};
use fc_calib::fit::{tilt, Raw, G0};
use fc_hal::rotation::{sensor_to_body, Mat3};
use fc_hal::Rotation;
use fc_msgs::{ImuSample, MagSample, Message};
use fc_param_client::{Client, Link, Param};
use fc_params::CalParams;
use std::time::{Duration, Instant};

#[derive(Subcommand)]
pub enum CalCmd {
    /// Accelerometer: rest the vehicle on each of its six sides, in any
    /// order. Do this first.
    Accel {
        #[command(flatten)]
        opts: Options,
    },
    /// Level trim: stand the airframe exactly level and leave it still.
    Level {
        #[command(flatten)]
        opts: Options,
    },
    /// Compass: turn the vehicle slowly through every direction, away from
    /// steel, magnets and mains cables.
    Mag {
        #[command(flatten)]
        opts: Options,
    },
    /// Show attitude, field and the estimator's compass limits, once a second.
    Check {
        /// Stop after this many seconds.
        #[arg(long, short, default_value_t = 60)]
        seconds: u64,
    },
}

#[derive(clap::Args)]
pub struct Options {
    /// Only show the result; change nothing on the board.
    #[arg(long)]
    dry_run: bool,
    /// Give up after this many seconds.
    #[arg(long, default_value_t = 300)]
    timeout: u64,
}

/// No sensor message for this long: something is wrong.
const SILENCE: Duration = Duration::from_secs(5);

pub fn run(port: &str, baud: u32, cmd: &CalCmd) -> Result<()> {
    execute(param::connect(port, baud)?, cmd)
}

fn execute<L: Link>(mut board: Client<L>, cmd: &CalCmd) -> Result<()> {
    let s = board.status()?;
    // What the board says about its values must be what its drivers run on.
    if s.staged || s.reboot_needed {
        return Err("some changes aren't in use yet: save or undo them, then \
                    fc-link param reboot (see fc-link param status)"
            .into());
    }
    let setup = Setup::read(&board.params()?)?;
    let (opts, values) = match cmd {
        CalCmd::Check { seconds } => return check(&mut board, &setup, *seconds),
        CalCmd::Accel { opts } => (opts, accel(&mut board, &setup, opts)?),
        CalCmd::Level { opts } => (opts, level(&mut board, &setup, opts)?),
        CalCmd::Mag { opts } => (opts, mag(&mut board, &setup, opts)?),
    };
    for (name, v) in &values {
        let v: Vec<String> = v.iter().map(|x| format!("{x:.5}")).collect();
        println!("{name} = [{}]", v.join(", "));
    }
    if opts.dry_run {
        println!("dry run: the board is unchanged");
        return Ok(());
    }
    // Saving keeps everything the board has in use, not only the calibration.
    if s.unsaved || s.arming_blocked {
        return Err(
            "not stored: the board has other changes to look at and save \
                    first (see fc-link param status), then calibrate again"
                .into(),
        );
    }
    let staged = values
        .iter()
        .try_for_each(|(name, v)| board.stage(name, v))
        .and_then(|()| board.apply());
    if let Err(e) = staged {
        let _ = board.discard();
        return Err(format!("{e}. Nothing was changed").into());
    }
    board
        .save()
        .map_err(|e| format!("not saved: {e}. A restart brings the old calibration back"))?;
    board.reboot()?;
    println!("saved; the board is restarting with it");
    Ok(())
}

/// What the board runs on now.
struct Setup {
    raw: Raw,
    /// Local magnetic field in the estimator's reference, NED, G.
    field_n: [f64; 3],
    norm_gate: f64,
    dip_gate: f64,
}

impl Setup {
    fn read(params: &[Param]) -> Result<Self> {
        let get = |name: &str| -> Result<&[f64]> {
            let p = params.iter().find(|p| p.name == name);
            Ok(&p
                .ok_or("the board's firmware has no sensor calibration")?
                .values)
        };
        let rotation = |name: &str| -> Result<Mat3> {
            let v = one(get(name)?)?;
            let r = Rotation::try_from(v as u8).map_err(|v| format!("{name}: {v} unknown"))?;
            Ok(r.matrix())
        };
        let imu = Rotation::try_from(one(get("board.imu_rot")?)? as u8);
        let brd = Rotation::try_from(one(get("board.rot_b_brd")?)? as u8);
        let (Ok(imu), Ok(brd)) = (imu, brd) else {
            return Err("unknown sensor mounting in board.*".into());
        };
        let s = array::<9>(get("cal.mag_softiron")?)?.map(|x| x as f32);
        let cal = CalParams {
            accel_bias: array(get("cal.accel_bias")?)?.map(|x| x as f32),
            accel_scale: array(get("cal.accel_scale")?)?.map(|x| x as f32),
            board_level: array(get("cal.board_level")?)?.map(|x| x as f32),
            mag_offset: array(get("cal.mag_offset")?)?.map(|x| x as f32),
            mag_softiron: [[s[0], s[1], s[2]], [s[3], s[4], s[5]], [s[6], s[7], s[8]]],
        };
        let raw = Raw::new(&cal, &sensor_to_body(brd, imu), &rotation("board.mag_rot")?);
        Ok(Self {
            raw: raw.ok_or("the stored calibration can't be undone; reset cal.* first")?,
            field_n: array(get("est.mag_ref_n")?)?,
            norm_gate: one(get("est.mag_norm_gate")?)?,
            dip_gate: one(get("est.mag_dip_gate")?)?,
        })
    }
}

fn array<const N: usize>(v: &[f64]) -> Result<[f64; N]> {
    Ok(v.try_into()
        .map_err(|_| "a parameter has another size than this program expects")?)
}

fn one(v: &[f64]) -> Result<f64> {
    array::<1>(v).map(|[x]| x)
}

/// Parameters to write.
type Values = Vec<(&'static str, Vec<f64>)>;

enum Sample {
    Imu(ImuSample),
    Mag(MagSample),
}

/// Feed `each` the board's valid sensor samples until it returns something.
fn watch<L: Link, T>(
    board: &mut Client<L>,
    timeout: u64,
    wanted: u8,
    mut each: impl FnMut(Sample) -> Option<T>,
) -> Result<T> {
    let start = Instant::now();
    let mut last = start;
    while start.elapsed() < Duration::from_secs(timeout) {
        let mut done = None;
        board.listen(|f| {
            let s = match f.id {
                ImuSample::ID => f
                    .parse()
                    .ok()
                    .filter(|m: &ImuSample| m.valid)
                    .map(Sample::Imu),
                MagSample::ID => f
                    .parse()
                    .ok()
                    .filter(|m: &MagSample| m.valid)
                    .map(Sample::Mag),
                _ => None,
            };
            let Some(s) = s else { return };
            if f.id == wanted {
                last = Instant::now();
            }
            if done.is_none() {
                done = each(s);
            }
        })?;
        if let Some(t) = done {
            return Ok(t);
        }
        if last.elapsed() > SILENCE {
            return Err(match wanted {
                ImuSample::ID => {
                    "no valid IMU samples: the board must lie still for a second after it starts, \
                     and a HIL build sends none"
                }
                _ => "no valid compass samples: is the GPS module connected?",
            }
            .into());
        }
    }
    Err("time is up. Nothing was changed".into())
}

/// What is up on a side, from the specific force in body axes.
fn side_name(up: [f64; 3]) -> &'static str {
    let [x, y, z] = up;
    match (x.round() as i8, y.round() as i8, z.round() as i8) {
        (1, _, _) => "nose up",
        (-1, _, _) => "nose down",
        (_, 1, _) => "left side down",
        (_, -1, _) => "right side down",
        (_, _, -1) => "level",
        _ => "upside down",
    }
}

fn accel<L: Link>(board: &mut Client<L>, setup: &Setup, opts: &Options) -> Result<Values> {
    let name = |side| side_name(setup.raw.to_body(SixSides::up(side)));
    println!(
        "Rest the vehicle on each side for about 8 seconds, hands off, in any order. Ten degrees \
         off is fine."
    );
    let mut rest = Rest::default();
    let mut six = SixSides::default();
    watch(board, opts.timeout, ImuSample::ID, |s| {
        let Sample::Imu(m) = s else { return None };
        let mean = rest.add(setup.raw.accel(m.accel_b), m.gyro_b)?;
        let before = six.sides;
        let Some(side) = six.add(mean) else {
            println!("  too far off: put it flat on a side");
            return None;
        };
        // Still on a side that is done: a fresher average, nothing to say.
        if before[side].is_some() {
            return None;
        }
        let left: Vec<_> = (0..6)
            .filter(|&i| six.sides[i].is_none())
            .map(name)
            .collect();
        if left.is_empty() {
            println!("  {}: done", name(side));
            return Some(());
        }
        println!("  {}: done. Still to do: {}", name(side), left.join(", "));
        None
    })?;
    let c = six.fit().map_err(|e| match e {
        AccelError::NoSolution => {
            "the six sides don't fit together. Nothing was changed, try again"
        }
        AccelError::Implausible => {
            "the result is far outside what the chip can have. Nothing was changed. Was it moved, \
             or held in the hand?"
        }
    })?;
    Ok(vec![
        ("cal.accel_bias", c.bias.to_vec()),
        ("cal.accel_scale", c.scale.to_vec()),
    ])
}

fn level<L: Link>(board: &mut Client<L>, setup: &Setup, opts: &Options) -> Result<Values> {
    println!("Keep the airframe level and still.");
    let mut rest = Rest::default();
    let mean = watch(board, opts.timeout, ImuSample::ID, |s| {
        let Sample::Imu(m) = s else { return None };
        rest.add(setup.raw.untrimmed(m.accel_b), m.gyro_b)
    })?;
    let trim = level_trim(mean);
    let [roll, pitch] = trim.map(f64::to_degrees);
    println!("the board sits {roll:+.1} deg in roll and {pitch:+.1} deg in pitch");
    if roll.abs().max(pitch.abs()) > 15.0 {
        return Err(
            "more than 15 deg: the airframe isn't level, or board.*_rot is wrong. \
                    Nothing was changed"
                .into(),
        );
    }
    Ok(vec![("cal.board_level", trim.to_vec())])
}

fn mag<L: Link>(board: &mut Client<L>, setup: &Setup, opts: &Options) -> Result<Values> {
    println!(
        "Turn the vehicle slowly: a full circle level, on its nose, on its tail, on each side \
         and upside down."
    );
    let expected = norm(setup.field_n);
    let mut fit = MagFit::default();
    let mut said = Instant::now();
    let mut problem = None;
    let found = watch(board, opts.timeout, MagSample::ID, |s| {
        let Sample::Mag(m) = s else { return None };
        fit.add(setup.raw.mag(m.field_b));
        if said.elapsed() < Duration::from_secs(1) {
            return None;
        }
        said = Instant::now();
        match fit.fit(expected) {
            Ok(c) => return Some(c),
            Err(MagError::NeedMore { cells }) => {
                println!("  {cells} of {CELLS} directions (needs {CELLS_NEEDED})");
            }
            Err(e) => {
                // More turning may still average it out.
                println!("  {}", explain(e, expected));
                problem = Some(e);
            }
        }
        None
    });
    let c = match (found, problem) {
        (Ok(c), _) => c,
        (Err(_), Some(e)) => {
            return Err(format!("{}. Nothing was changed", explain(e, expected)).into())
        }
        (Err(e), None) => return Err(e),
    };
    println!(
        "field {:.3} G (expected {expected:.3}), hard iron {:.3} G, residual {:.1} %, {} of {CELLS} directions",
        c.strength,
        norm(c.offset),
        c.residual * 100.0,
        c.cells
    );
    if norm(c.offset) > expected {
        println!(
            "note: the hard iron is stronger than Earth's field. It is corrected, but look for a \
             magnet or steel near the compass: it changes with temperature and when parts move"
        );
    }
    Ok(vec![
        ("cal.mag_offset", c.offset.to_vec()),
        ("cal.mag_softiron", c.softiron.concat()),
    ])
}

fn explain(e: MagError, expected: f64) -> String {
    match e {
        MagError::NeedMore { cells } => format!("only {cells} of {CELLS} directions seen"),
        MagError::Residual(r) => format!(
            "the field isn't steady ({:.0} % off): move away from steel and cables",
            r * 100.0
        ),
        MagError::Stretched(r) => {
            format!("the field is stretched {r:.1} times: steel too close to the compass")
        }
        MagError::Strength(g) => format!(
            "the field is {g:.2} G, expected {expected:.2} (est.mag_ref_n): wrong place, or \
             disturbed"
        ),
    }
}

fn check<L: Link>(board: &mut Client<L>, setup: &Setup, seconds: u64) -> Result<()> {
    let start = Instant::now();
    let mut said = start;
    let mut force = [0.0; 3];
    let mut n = 0.0;
    watch(board, seconds + 1, ImuSample::ID, |s| {
        match s {
            Sample::Imu(m) => {
                for (f, x) in force.iter_mut().zip(m.accel_b) {
                    *f += f64::from(x);
                }
                n += 1.0;
            }
            Sample::Mag(m) if n > 0.0 && said.elapsed() >= Duration::from_secs(1) => {
                said = Instant::now();
                let f = force.map(|x| x / n);
                (force, n) = ([0.0; 3], 0.0);
                println!("{}", report(f, m.field_b.map(f64::from), setup));
            }
            Sample::Mag(_) => {}
        }
        (start.elapsed() >= Duration::from_secs(seconds)).then_some(())
    })
}

/// One line for a resting average `f` and a field `b`, both in body axes.
fn report(f: [f64; 3], b: [f64; 3], setup: &Setup) -> String {
    let [roll, pitch] = tilt(f);
    // Down is against the specific force.
    let down = -(0..3).map(|i| f[i] * b[i]).sum::<f64>() / norm(f);
    let (sr, cr) = roll.sin_cos();
    let (sp, cp) = pitch.sin_cos();
    let north = b[0] * cp + (b[1] * sr + b[2] * cr) * sp;
    let east = b[1] * cr - b[2] * sr;
    let heading = (-east).atan2(north).to_degrees().rem_euclid(360.0);

    let expected = norm(setup.field_n);
    let strength = norm(b) / expected - 1.0;
    let dip = (down / norm(b)).asin() - (setup.field_n[2] / expected).asin();
    let ok = strength.abs() <= setup.norm_gate && dip.abs() <= setup.dip_gate;
    format!(
        "roll {:+6.1} pitch {:+6.1} deg, |a| {:+.2} % | field {:+5.1} %, dip {:+5.1} deg, magnetic \
         heading {heading:3.0}: {}",
        roll.to_degrees(),
        pitch.to_degrees(),
        (norm(f) / G0 - 1.0) * 100.0,
        strength * 100.0,
        dip.to_degrees(),
        if ok {
            "compass ok"
        } else {
            "THE ESTIMATOR IGNORES THE COMPASS"
        }
    )
}

fn norm(v: [f64; 3]) -> f64 {
    v.iter().map(|x| x * x).sum::<f64>().sqrt()
}

#[cfg(test)]
mod tests {
    //! The whole procedure against a simulated board: its real parameter
    //! server and its real correction, around sensors that are off.

    use super::*;
    use fc_calib::Correction;
    use fc_core::param_server::{ack, ParamServer, ServerConfig, Todo};
    use fc_frame::Deframer;
    use fc_msgs::{ParamCommand, ParamRequest, ParamResult, ParamWrite};
    use fc_params::store::Loaded;
    use fc_params::table::Limits;
    use fc_params::VehicleParams;
    use std::cell::RefCell;
    use std::collections::VecDeque;
    use std::rc::Rc;

    /// What the vehicle is doing, by sim time in s: attitude as "up" and the
    /// field, both in body axes, and whether it is being moved.
    type Motion = fn(f64) -> ([f64; 3], [f64; 3], bool);

    struct Board {
        /// Survives a restart.
        flash: VehicleParams,
        server: ParamServer,
        correction: Correction,
        /// What the sensors really are like.
        truth: CalParams,
        motion: Motion,
        rx: Deframer,
        out: VecDeque<u8>,
        samples: u64,
    }

    fn mounting(p: &VehicleParams) -> (Mat3, Mat3) {
        let r = |v: u8| Rotation::try_from(v).unwrap();
        (
            sensor_to_body(r(p.board.rot_b_brd), r(p.board.imu_rot)),
            r(p.board.mag_rot).matrix(),
        )
    }

    impl Board {
        fn new(truth: CalParams) -> Self {
            let mut p = VehicleParams::default();
            p.board.imu_rot = Rotation::Roll180Yaw180 as u8;
            p.board.mag_rot = Rotation::Yaw180 as u8;
            Self {
                flash: p,
                server: boot(p),
                correction: Correction::new(&p.cal, &mounting(&p).0, &mounting(&p).1),
                truth,
                motion: level_on_the_bench,
                rx: Deframer::new(),
                out: VecDeque::new(),
                samples: 0,
            }
        }

        fn restart(&mut self) {
            let p = self.flash;
            self.server = boot(p);
            self.correction = Correction::new(&p.cal, &mounting(&p).0, &mounting(&p).1);
        }

        fn send<M: Message>(&mut self, m: &M) {
            let mut b = [0; fc_frame::MAX_WIRE_LEN];
            let n = fc_frame::encode(m, &mut b).unwrap();
            self.out.extend(&b[..n]);
        }

        /// One millisecond of sensor messages.
        fn sample(&mut self) {
            self.samples += 1;
            let t = self.samples as f64 * 1e-3;
            let (up, field, moving) = (self.motion)(t);
            let (imu, mag) = mounting(&self.flash);
            // `truth` with its trim says how airframe → chip really is, and
            // `Raw` undoes a correction: together, what a chip measures.
            let real = Raw::new(&self.truth, &imu, &mag).unwrap();
            let wobble = |k: f64| 0.02 * (t * k).sin();
            let f = [0, 1, 2].map(|i| (up[i] * G0 + wobble(300.0 + 70.0 * i as f64)) as f32);
            let chip = real.accel(f).map(|x| x as f32);
            let c = self.correction;
            self.send(&ImuSample {
                t_us: self.samples * 1000,
                accel_b: c.accel.apply(c.imu_r_b_s.apply(chip)),
                gyro_b: [if moving { (t * 20.0).sin() as f32 } else { 0.0 }; 3],
                valid: true,
                ..Default::default()
            });
            if self.samples.is_multiple_of(10) {
                let chip = real.mag(field.map(|x| x as f32)).map(|x| x as f32);
                self.send(&MagSample {
                    t_us: self.samples * 1000,
                    field_b: c.mag.apply(mag.apply(chip)),
                    valid: true,
                    ..Default::default()
                });
            }
        }

        fn frame(&mut self, id: u8, f: &fc_frame::Frame) {
            match id {
                ParamRequest::ID => {
                    let r: ParamRequest = f.parse().unwrap();
                    let (from, n) = (r.first, r.count);
                    match r.what {
                        ParamRequest::STATUS => self.send(&self.server.status(0)),
                        ParamRequest::INFO => {
                            for i in from..from.saturating_add(n) {
                                let Some(m) = self.server.info(i) else { break };
                                self.send(&m);
                            }
                        }
                        _ => {
                            for i in from..from.saturating_add(n) {
                                let mut e = 0;
                                while let Some(m) = self.server.value(i, e) {
                                    self.send(&m);
                                    e += 1;
                                }
                            }
                        }
                    }
                }
                ParamWrite::ID => {
                    let a = self.server.write(&f.parse().unwrap());
                    self.send(&a);
                }
                ParamCommand::ID => {
                    let c: ParamCommand = f.parse().unwrap();
                    match self.server.command(&c, false) {
                        Err(a) => return self.send(&a),
                        Ok(Todo::Apply) => self.server.applied(),
                        Ok(Todo::Save) => {
                            self.flash = *self.server.active();
                            self.server.saved();
                        }
                        Ok(Todo::Reboot) => self.restart(),
                        Ok(Todo::Nothing) => {}
                    }
                    self.send(&ack(c.op, ParamResult::Ok));
                }
                _ => {}
            }
        }
    }

    fn boot(p: VehicleParams) -> ParamServer {
        let mut defaults = p;
        defaults.cal = CalParams::default();
        let cfg = ServerConfig {
            limits: Limits { outputs: 4, fixed_home: false },
            storage: true,
            no_reboot: false,
        };
        ParamServer::new(cfg, defaults, p, Loaded::default())
    }

    #[derive(Clone)]
    struct Cable(Rc<RefCell<Board>>);

    impl Link for Cable {
        fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
            let mut b = self.0.borrow_mut();
            while b.out.len() < buf.len() {
                b.sample();
            }
            let n = buf.len();
            for (to, from) in buf.iter_mut().zip(b.out.drain(..n)) {
                *to = from;
            }
            Ok(buf.len())
        }
        fn write_all(&mut self, bytes: &[u8]) -> std::io::Result<()> {
            let mut b = self.0.borrow_mut();
            for &x in bytes {
                let mut rx = std::mem::take(&mut b.rx);
                if let Some(Ok(f)) = rx.push(x) {
                    b.frame(f.id, &f);
                }
                b.rx = rx;
            }
            Ok(())
        }
    }

    /// `est.mag_ref_n`, roughly, for a vehicle pointing north.
    const FIELD: [f64; 3] = [0.184_25, 0.048_91, 0.490_13];

    fn level_on_the_bench(_: f64) -> ([f64; 3], [f64; 3], bool) {
        ([0.0, 0.0, -1.0], FIELD, false)
    }

    /// Three seconds per side, moved for the last half second.
    fn six_sides(t: f64) -> ([f64; 3], [f64; 3], bool) {
        let k = (t / 3.0) as usize;
        let mut up = [0.05, 0.05, 0.05];
        up[k / 2 % 3] = if k.is_multiple_of(2) { 1.0 } else { -1.0 };
        let n = norm(up);
        (up.map(|x| x / n), FIELD, t % 3.0 > 2.5)
    }

    /// A spiral over the whole sphere, 20 s from pole to pole.
    fn tumble(t: f64) -> ([f64; 3], [f64; 3], bool) {
        let z = (t / 20.0 * std::f64::consts::PI).cos();
        let r = (1.0 - z * z).max(0.0).sqrt();
        let (s, c) = (t * 4.0).sin_cos();
        (
            [0.0, 0.0, -1.0],
            [r * c, r * s, z].map(|x| x * norm(FIELD)),
            true,
        )
    }

    fn cal(board: &Cable, motion: Motion, cmd: fn(Options) -> CalCmd) {
        board.0.borrow_mut().motion = motion;
        board.0.borrow_mut().samples = 0;
        let opts = Options {
            dry_run: false,
            timeout: 20,
        };
        execute(Client::connect(board.clone()).unwrap(), &cmd(opts)).unwrap();
    }

    #[test]
    fn calibrates_a_board_from_start_to_end() {
        let truth = CalParams {
            accel_bias: [0.12, -0.2, 0.3],
            accel_scale: [1.01, 0.99, 1.02],
            board_level: [-0.055, -0.04],
            mag_offset: [0.08, 0.51, -0.1],
            mag_softiron: [[1.1, 0.05, 0.0], [0.05, 0.95, -0.03], [0.0, -0.03, 1.0]],
        };
        let board = Cable(Rc::new(RefCell::new(Board::new(truth))));

        // Before: the estimator would ignore this compass.
        let seen = |b: &Cable| {
            let mut c = Client::connect(b.clone()).unwrap();
            let setup = Setup::read(&c.params().unwrap()).unwrap();
            let (mut f, mut m) = (None, None);
            while f.is_none() || m.is_none() {
                c.listen(|x| match x.id {
                    ImuSample::ID => f = x.parse::<ImuSample>().ok(),
                    MagSample::ID => m = x.parse::<MagSample>().ok(),
                    _ => {}
                })
                .unwrap();
            }
            let (f, m) = (f.unwrap().accel_b, m.unwrap().field_b);
            (f, m, report(f.map(f64::from), m.map(f64::from), &setup))
        };
        assert!(seen(&board).2.contains("IGNORES"));

        cal(&board, six_sides, |opts| CalCmd::Accel { opts });
        cal(&board, level_on_the_bench, |opts| CalCmd::Level { opts });
        cal(&board, tumble, |opts| CalCmd::Mag { opts });

        let found = board.0.borrow().flash.cal;
        let near = |a: &[f32], b: &[f32], tol: f32| {
            for (x, y) in a.iter().zip(b) {
                assert!((x - y).abs() < tol, "{a:?} vs {b:?}");
            }
        };
        near(&found.accel_bias, &truth.accel_bias, 0.01);
        near(&found.accel_scale, &truth.accel_scale, 0.001);
        near(&found.board_level, &truth.board_level, 0.002);
        near(&found.mag_offset, &truth.mag_offset, 0.003);

        board.0.borrow_mut().motion = level_on_the_bench;
        let (f, m, line) = seen(&board);
        near(&f, &[0.0, 0.0, -9.806_65], 0.05);
        near(&m, &FIELD.map(|x| x as f32), 0.006);
        assert!(line.contains("compass ok"), "{line}");
        // 14.9° east of north is where this field points, so a vehicle
        // facing true north has magnetic heading 345.
        assert!(line.contains("heading 345"), "{line}");
    }

    #[test]
    fn unsaved_changes_are_not_saved_along() {
        let board = Cable(Rc::new(RefCell::new(Board::new(CalParams::default()))));
        let mut c = Client::connect(board.clone()).unwrap();
        c.stage("rate.kp", &[0.3, 0.3, 0.3]).unwrap();
        c.apply().unwrap();
        let opts = Options {
            dry_run: false,
            timeout: 20,
        };
        let e = execute(c, &CalCmd::Level { opts }).unwrap_err();
        assert!(e.to_string().contains("not stored"), "{e}");
        assert_eq!(
            board.0.borrow().flash.core.rate.kp[0],
            VehicleParams::default().core.rate.kp[0]
        );
    }
}
