//! Parameter files: a vehicle's configuration as text, to keep in git, diff,
//! and load onto a board. One parameter a line, valid TOML:
//!
//! ```text
//! # 7" quad, first tune
//! rate.kp = [0.21, 0.21, 0.4]
//! ml.rtl_alt = 20   # m
//! ```

use crate::{Kind, Param};
use std::fmt::Write;

/// The values of one parameter as they appear in a file.
pub fn values_text(kind: Kind, values: &[f64]) -> String {
    let one = |v: &f64| match kind {
        // The shortest text that gives the same f32 back.
        Kind::F32 => (*v as f32).to_string(),
        Kind::Bool => (*v != 0.0).to_string(),
        _ => v.to_string(),
    };
    match values {
        [v] => one(v),
        many => format!("[{}]", many.iter().map(one).collect::<Vec<_>>().join(", ")),
    }
}

/// A file holding `params`, in order.
pub fn write<'a>(params: impl IntoIterator<Item = &'a Param>) -> String {
    let mut out = String::new();
    for p in params {
        let _ = write!(out, "{} = {}", p.name, values_text(p.kind, &p.values));
        if !p.unit.is_empty() {
            let _ = write!(out, "  # {}", p.unit);
        }
        out.push('\n');
    }
    out
}

/// Values as typed: `0.2`, `true`, `[1, 2, 3]` or `1, 2, 3`.
pub fn parse_values(s: &str) -> Result<Vec<f64>, String> {
    let s = s.trim();
    let inner = match s.strip_prefix('[') {
        Some(rest) => rest
            .strip_suffix(']')
            .ok_or_else(|| format!("`{s}`: missing ]"))?,
        None => s,
    };
    inner
        .trim()
        .trim_end_matches(',')
        .split(',')
        .map(|v| match v.trim() {
            "true" => Ok(1.0),
            "false" => Ok(0.0),
            v => v.parse().map_err(|_| format!("`{v}` is not a number")),
        })
        .collect()
}

/// Read a file: name and values of every line that sets one.
pub fn read(text: &str) -> Result<Vec<(String, Vec<f64>)>, String> {
    let mut out: Vec<(String, Vec<f64>)> = Vec::new();
    for (i, line) in text.lines().enumerate() {
        let line = line.split('#').next().unwrap_or_default().trim();
        if line.is_empty() {
            continue;
        }
        let at = |e: String| format!("line {}: {e}", i + 1);
        let (name, value) = line
            .split_once('=')
            .ok_or_else(|| at("expected `name = value`".into()))?;
        let name = name.trim().to_string();
        if out.iter().any(|(n, _)| *n == name) {
            return Err(at(format!("{name} is set twice")));
        }
        out.push((name, parse_values(value).map_err(at)?));
    }
    Ok(out)
}

#[cfg(test)]
mod tests {
    use super::*;

    fn param(name: &str, kind: Kind, unit: &str, values: &[f64]) -> Param {
        Param {
            index: 0,
            name: name.into(),
            unit: unit.into(),
            kind,
            needs_reboot: false,
            min: 0.0,
            max: 1.0,
            values: values.into(),
            defaults: values.into(),
        }
    }

    #[test]
    fn a_file_reads_back_exactly() {
        let kp: Vec<f64> = [0.19f32, 0.0085, 1.0 / 3.0].map(f64::from).into();
        let ps = [
            param("rate.kp", Kind::F32, "s/rad", &kp),
            param(
                "est.home_lon_rad",
                Kind::F64,
                "rad",
                &[-2.135_087_718_461_342_4],
            ),
            param("rc.map", Kind::U8, "channel", &[1.0, 2.0]),
            param("est.acc_gating", Kind::Bool, "", &[1.0]),
        ];
        let text = write(&ps);
        assert!(
            text.contains("rate.kp = [0.19, 0.0085, 0.33333334]  # s/rad\n"),
            "{text}"
        );
        assert!(text.contains("est.acc_gating = true\n"), "{text}");
        for ((name, values), p) in read(&text).unwrap().iter().zip(&ps) {
            assert_eq!(name, &p.name);
            for (a, b) in values.iter().zip(&p.values) {
                match p.kind {
                    Kind::F32 => assert_eq!(*a as f32, *b as f32),
                    _ => assert_eq!(a, b),
                }
            }
        }
    }

    #[test]
    fn mistakes_name_the_line() {
        assert_eq!(read("\n# x\n").unwrap(), vec![]);
        assert!(read("a.b = 1\nrate.kp 3")
            .unwrap_err()
            .starts_with("line 2"));
        assert!(read("a.b = [1, x]").unwrap_err().contains("`x`"));
        assert!(read("a.b = [1, 2").unwrap_err().contains("missing ]"));
        assert!(read("a.b = 1\na.b = 2").unwrap_err().contains("twice"));
        assert!(read("a.b =").unwrap_err().contains("not a number"));
    }
}
