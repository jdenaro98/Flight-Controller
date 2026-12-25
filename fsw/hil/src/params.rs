//! Put the simulated vehicle's parameters on the board (M7, ICD-007
//! "Parameters"), so HIL flies whatever the simulator flies. They go to the
//! board's RAM only: `hil` firmware has no parameter storage, and the real
//! vehicle's stored set isn't touched.

use crate::port::Port;
use crate::{Error, Result};
use fc_core::control_loop::CoreParams;
use fc_param_client::{Client, Link};
use fc_params::table::{validate, Limits, TABLE};
use fc_params::VehicleParams;

/// `f32` parameters that can't be uploaded may differ by this much, relative:
/// the JSON holds them as decimal text.
const REL_TOL: f64 = 1e-6;

struct OnPort<'a>(&'a mut dyn Port);

impl Link for OnPort<'_> {
    fn read(&mut self, buf: &mut [u8]) -> std::io::Result<usize> {
        self.0.read(buf)
    }
    fn write_all(&mut self, bytes: &[u8]) -> std::io::Result<()> {
        self.0.write_all(bytes)
    }
}

/// Make the board fly `want`. No session may be running. Returns how many
/// parameters had to change.
pub fn upload(port: &mut dyn Port, want: &CoreParams) -> Result<usize> {
    fixed_differences(want)?;
    let want = vehicle(want);
    // Found here, a mistake gets a better message than the board's refusal.
    let limits = Limits {
        outputs: fc_params::alloc::MAX_MOTORS as u8,
        fixed_home: true,
    };
    validate(&want, limits)
        .map_err(|name| Error::Setup(format!("the simulator's {name} can't be flown")))?;

    let failed = |e: fc_param_client::Error| Error::Setup(format!("parameter upload: {e}"));
    let mut board = Client::connect(OnPort(port)).map_err(failed)?;
    // Whatever an interrupted upload left behind.
    board.discard().map_err(failed)?;
    let on_board = board.params().map_err(failed)?;
    let mut changed = 0;
    for d in TABLE.iter().filter(|d| is_core(d.name)) {
        let values: Vec<f64> = (0..usize::from(d.len)).map(|i| d.get(&want, i)).collect();
        let same = on_board
            .iter()
            .any(|p| p.name == d.name && p.values == values);
        if !same {
            board.stage(d.name, &values).map_err(failed)?;
            changed += 1;
        }
    }
    if changed > 0 {
        board.apply().map_err(failed)?;
    }
    Ok(changed)
}

/// The board's wiring, mounting and calibration (`board.*`, `esc.*`, `cal.*`)
/// aren't the simulator's business: nothing in a HIL run reads them.
fn is_core(name: &str) -> bool {
    !["board.", "esc.", "cal."]
        .iter()
        .any(|group| name.starts_with(group))
}

fn vehicle(core: &CoreParams) -> VehicleParams {
    VehicleParams {
        core: *core,
        ..Default::default()
    }
}

/// What the parameter table leaves out (nominal steps, atmosphere) is compiled
/// into the firmware, so the simulator must use the same.
fn fixed_differences(sim: &CoreParams) -> Result<()> {
    let want = vehicle(sim);
    let mut board = VehicleParams::default();
    for d in TABLE {
        for i in 0..usize::from(d.len) {
            // A value out of range stays different and is reported here too.
            let _ = d.set(&mut board, i, d.get(&want, i));
        }
    }
    let d = diff(sim, &board.core);
    if d.is_empty() {
        return Ok(());
    }
    Err(Error::Setup(format!(
        "the simulator uses values the firmware can't take:\n  {}",
        d.join("\n  ")
    )))
}

/// Both structs hold only named numbers, so their pretty debug output has the
/// same lines in the same order.
fn diff(sim: &CoreParams, board: &CoreParams) -> Vec<String> {
    let (a, b) = (format!("{sim:#?}"), format!("{board:#?}"));
    let mut group = "";
    let mut field = "";
    let mut out = Vec::new();
    for (x, y) in a.lines().zip(b.lines()) {
        let depth = x.len() - x.trim_start().len();
        let name = x.trim().split(':').next().unwrap_or("");
        match depth {
            4 => group = name,
            8 => field = name,
            _ => {}
        }
        if !same(value(x), value(y)) {
            out.push(format!(
                "{group}.{field}: simulator {}, firmware {}",
                value(x),
                value(y)
            ));
        }
    }
    out
}

fn value(line: &str) -> &str {
    line.rsplit(": ")
        .next()
        .unwrap_or(line)
        .trim()
        .trim_end_matches(',')
}

fn same(a: &str, b: &str) -> bool {
    match (a.parse::<f64>(), b.parse::<f64>()) {
        (Ok(x), Ok(y)) => (x - y).abs() <= REL_TOL * x.abs().max(y.abs()),
        _ => a == b,
    }
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn only_what_cannot_be_uploaded_is_refused() {
        let mut sim = CoreParams::hil_quad_x_7in();
        sim.ml.rtl_alt = 15.0;
        sim.ml.mode_slots[2] = 1;
        assert!(fixed_differences(&sim).is_ok());
        sim.est.g *= 1.0 + 1e-7; // rounding, not a difference
        assert!(fixed_differences(&sim).is_ok());

        sim.rate.dt = 2e-3;
        sim.pos.kp[1] = 99.0;
        let e = fixed_differences(&sim).unwrap_err().to_string();
        assert!(e.contains("pos.kp: simulator 99.0, firmware 1.0"), "{e}");
        assert!(e.contains("rate.dt: simulator 0.002, firmware 0.001"), "{e}");
    }
}
