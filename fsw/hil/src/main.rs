//! `fc-hil`: flies the board's `hil` firmware from the PC (M6, ICD-007 "HIL").
//!
//! ```text
//! fc-hil fly                       # built-in plant, lockstep, no MATLAB needed
//! fc-hil fly --rate 1000           # the same, held to real time
//! fc-hil fly --gps-home            # home from GPS on arming, as in real flight
//! fc-hil replay                    # Simulink's closed-loop vectors (quad_est)
//! fc-hil faults                    # simulator stops, damaged and lost frames
//! fc-hil --port virtual fly        # no board: the core runs in this program
//! ```
//!
//! Flash the board first: `cargo run --release --features hil` in
//! `fsw/boards/nucleo-f767zi`. Exits with 1 if a check fails.

use clap::{Parser, Subcommand};
use fc_core::control_loop::CoreParams;
use fc_hil::port::{self, LINK_BAUD, VIRTUAL};
use fc_hil::session::Session;
use fc_hil::{faults, fly, replay, report};
use std::path::PathBuf;
use std::process::ExitCode;

#[derive(Parser)]
#[command(version, about)]
struct Args {
    /// Serial port, or `virtual`. Default: the one ST-LINK port found.
    #[arg(long, short, default_value = "")]
    port: String,
    #[command(subcommand)]
    cmd: Cmd,
}

#[derive(Subcommand)]
enum Cmd {
    /// Scripted flight on a small built-in plant, checked against the same
    /// flight core on the PC.
    Fly {
        /// Sim time to fly.
        #[arg(long, short, default_value_t = fly::FLIGHT_S)]
        seconds: f64,
        /// Hold steps to this rate (1000 = real time). Default: lockstep.
        #[arg(long, short)]
        rate: Option<f64>,
        /// Take home from GPS on arming, as flight firmware does, instead of
        /// the simulator's fixed home.
        #[arg(long)]
        gps_home: bool,
    },
    /// Replay the closed-loop test vectors through the board.
    Replay {
        /// Its parameters are uploaded first, so any run will do.
        #[arg(long, default_value = "quad_est")]
        run: String,
        /// Default: models/test-vectors/closed_loop in this repository.
        #[arg(long)]
        dir: Option<PathBuf>,
        /// Stop after this many steps.
        #[arg(long)]
        steps: Option<usize>,
        /// Hold steps to this rate (1000 = real time). Default: lockstep.
        #[arg(long, short)]
        rate: Option<f64>,
    },
    /// Break the link in flight and check that the board copes.
    Faults,
}

fn main() -> ExitCode {
    let args = Args::parse();
    match run(&args) {
        Ok(true) => {
            println!("PASS");
            ExitCode::SUCCESS
        }
        Ok(false) => {
            println!("FAIL");
            ExitCode::FAILURE
        }
        Err(e) => {
            eprintln!("fc-hil: {e}");
            ExitCode::FAILURE
        }
    }
}

fn run(args: &Args) -> fc_hil::Result<bool> {
    if args.port == VIRTUAL {
        println!("virtual board: nothing below says anything about the target");
    }
    match &args.cmd {
        Cmd::Fly {
            seconds,
            rate,
            gps_home,
        } => {
            let mut p = CoreParams::hil_quad_x_7in();
            if *gps_home {
                p.est.home_source = 0;
            }
            let mut s = Session::new(port::open(&args.port, LINK_BAUD)?);
            let f = fly::fly_with(&mut s, p, *seconds, *rate)?;
            println!(
                "flight         {} steps, {} armed, up to {:.1} m, {:.0} deg tilt, landed {:.2} m from home{}",
                f.steps,
                f.armed_steps,
                f.max_altitude_m,
                f.max_tilt_rad.to_degrees(),
                f.landing_dist_m,
                if f.armed_at_end { ", STILL ARMED" } else { "" }
            );
            println!(
                "board vs PC    motors within {:.6} (step {}), armed differs on {} steps, {} of {} modes differ",
                f.motor_worst, f.motor_worst_step, f.armed_differs, f.modes_differ, f.modes_seen
            );
            late(*rate, f.late_steps, f.steps);
            let (text, healthy) = report::health(s.stats(), f.steps as f64 * 1e-3, f.wall_s);
            print!("{text}");
            Ok(healthy
                && f.motor_worst <= replay::REFERENCE_TOL
                && f.armed_differs == 0
                && f.modes_differ == 0)
        }
        Cmd::Replay {
            run,
            dir,
            steps,
            rate,
        } => {
            let dir = dir
                .clone()
                .unwrap_or_else(|| fc_vectors::root().join("closed_loop"));
            let v = replay::Vectors::load(&dir, run)?;
            let mut s = Session::new(port::open(&args.port, LINK_BAUD)?);
            let r = replay::replay(&mut s, v, *steps, *rate)?;
            println!(
                "board vs model {} steps, motors within {:.4} (step {}, limit {}), armed differs on {}",
                r.steps, r.vector_worst, r.vector_worst_step, replay::VECTOR_TOL, r.armed_differs
            );
            println!(
                "modes          {} received, {} differ, {} never reported",
                r.modes_seen, r.modes_differ, r.modes_missing
            );
            println!(
                "board vs PC    motors within {:.6} (step {}, limit {})",
                r.reference_worst,
                r.reference_worst_step,
                replay::REFERENCE_TOL
            );
            late(*rate, r.late_steps, r.steps);
            let (text, healthy) = report::health(s.stats(), r.steps as f64 * 1e-3, r.wall_s);
            print!("{text}");
            Ok(healthy && r.passed())
        }
        Cmd::Faults => {
            let all = faults::run_all(&args.port, LINK_BAUD)?;
            for o in &all {
                println!(
                    "{} {:24} {}",
                    if o.passed { "ok  " } else { "FAIL" },
                    o.name,
                    o.detail
                );
            }
            Ok(all.iter().all(|o| o.passed))
        }
    }
}

/// Late steps are reported, not judged (FW-4 "Done when" 5).
fn late(rate: Option<f64>, late: u64, steps: u64) {
    if let Some(hz) = rate {
        println!(
            "pacing         {late} of {steps} steps late at {hz} Hz ({:.2} %)",
            late as f64 * 100.0 / steps.max(1) as f64
        );
    }
}
