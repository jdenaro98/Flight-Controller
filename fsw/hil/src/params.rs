//! The board's flight core has its parameters compiled in until M7, so a run
//! only makes sense if the simulator flies the same ones. This compares them.

use fc_core::control_loop::CoreParams;
use std::path::Path;

/// `f32` parameters may differ by this much, relative: the JSON holds them as
/// decimal text.
const REL_TOL: f64 = 1e-6;

/// Compare a harness `<run>_fsw_params.json` with what `hil` board builds run
/// ([`CoreParams::hil_quad_x_7in`]). One line per difference; empty = same.
pub fn differences(json: &Path) -> Vec<String> {
    let sim = fc_sil::load_params(json);
    diff(&sim, &CoreParams::hil_quad_x_7in())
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
                "{group}.{field}: simulator {}, board {}",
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
    fn finds_scalar_and_array_differences_only() {
        let board = CoreParams::hil_quad_x_7in();
        assert_eq!(diff(&board, &board), Vec::<String>::new());
        let mut sim = board;
        sim.ml.rtl_alt = 15.0;
        sim.ml.mode_slots[2] = 1;
        sim.pos.hover_thrust *= 1.0 + 1e-7; // rounding, not a difference
        let d = diff(&sim, &board);
        assert_eq!(d.len(), 2, "{d:?}");
        assert!(
            d[0].starts_with("ml.mode_slots: simulator 1, board 4"),
            "{d:?}"
        );
        assert!(
            d[1].starts_with("ml.rtl_alt: simulator 15.0, board 6.0"),
            "{d:?}"
        );
    }
}
