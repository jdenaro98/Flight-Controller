//! Link and board numbers for the terminal, against FW-4 "Done when" 3.

use crate::port::LINK_BAUD;
use crate::session::Stats;
use std::fmt::Write as _;

/// FW-4: worst control step, µs.
pub const STEP_LIMIT_US: f32 = 100.0;
/// ICD-007: share of the link either way, %.
pub const LOAD_LIMIT_PCT: f64 = 65.0;

/// `sorted` must be ascending and not empty.
fn percentile(sorted: &[u32], p: f64) -> u32 {
    let i = ((sorted.len() - 1) as f64 * p).round() as usize;
    sorted[i]
}

/// Share of the link in use, 8N1.
fn load_pct(bytes: u64, wall_s: f64) -> f64 {
    bytes as f64 * 10.0 * 100.0 / (wall_s * f64::from(LINK_BAUD))
}

/// The report, and whether the link and the board were healthy.
pub fn health(s: &Stats, sim_s: f64, wall_s: f64) -> (String, bool) {
    let mut out = String::new();
    let mut rtt = s.round_trip_us.clone();
    rtt.sort_unstable();
    if let Some(max) = rtt.last() {
        let _ = writeln!(
            out,
            "round trip     p50 {} us, p99 {} us, max {max} us",
            percentile(&rtt, 0.5),
            percentile(&rtt, 0.99)
        );
    }
    let _ = writeln!(out, "speed          {:.2} x real time", sim_s / wall_s);
    let (up, down) = (load_pct(s.bytes_up, wall_s), load_pct(s.bytes_down, wall_s));
    // The limits are for 1 kHz; lockstep can run faster and load it more.
    let (up_1k, down_1k) = (up * wall_s / sim_s, down * wall_s / sim_s);
    let _ = writeln!(
        out,
        "link           up {up:.0} %, down {down:.0} % (at 1 kHz: {up_1k:.0} %, {down_1k:.0} %)"
    );
    let lost = s
        .lost_bytes_down
        .map_or("not measured".into(), |n| n.to_string());
    let _ = writeln!(
        out,
        "down           {} bad frames, {lost} lost bytes",
        s.bad_frames_down
    );
    let mut ok = s.bad_frames_down == 0
        && s.lost_bytes_down.unwrap_or(0) == 0
        && up_1k <= LOAD_LIMIT_PCT
        && down_1k <= LOAD_LIMIT_PCT;
    if let Some(h) = s.hil {
        let _ = writeln!(
            out,
            "up             {} bad frames, {} dropped, {} timeouts",
            h.bad_frames, h.dropped, h.timeouts
        );
        ok &= h.bad_frames == 0 && h.dropped == 0 && h.timeouts == 0;
    }
    let _ = writeln!(
        out,
        "control loop   {} overruns, {} missed, worst step {:.1} us",
        s.overruns, s.missed, s.step_max_us
    );
    ok &= s.overruns == 0 && s.missed == 0 && s.step_max_us <= STEP_LIMIT_US;
    (out, ok)
}
