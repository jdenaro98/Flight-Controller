//! Host-only reader for the Simulink back-to-back test vectors in
//! `models/test-vectors/` (FW-3 WP0). Used only by `cargo test`.
//!
//! Each vector set is a folder of CSVs (one row per model step, columns named
//! after the ICD bus fields, vectors split as `<field>_0`, `<field>_1`, ...)
//! and a params JSON. The MATLAB test suites write them and they are
//! gitignored, so a fresh checkout has none: [`set_dir`] then returns `None`
//! and the test skips with a hint, unless `FC_VECTORS_REQUIRED=1` is set, in
//! which case it fails.
//!
//! [`Checker`] compares one output column at a time against the expected
//! value with an absolute + relative tolerance and reports the first and the
//! worst mismatch per column, which is what you need to find where a port
//! diverges from the model.

pub mod params;

use std::collections::BTreeMap;
use std::fmt::Write as _;
use std::path::{Path, PathBuf};

/// `models/test-vectors/` in this repository.
pub fn root() -> PathBuf {
    Path::new(env!("CARGO_MANIFEST_DIR")).join("../../models/test-vectors")
}

/// Folder of vector set `set` (e.g. `"estimator"`) if `probe` exists in it.
/// Missing: prints how to regenerate it and returns `None`, or panics when
/// the environment variable `FC_VECTORS_REQUIRED` is `1`.
pub fn set_dir(set: &str, probe: &str, regenerate: &str) -> Option<PathBuf> {
    let dir = root().join(set);
    if dir.join(probe).is_file() {
        return Some(dir);
    }
    let msg = format!(
        "test vectors {}/{} not found: regenerate them with {} in MATLAB (they are gitignored)",
        set, probe, regenerate
    );
    if std::env::var("FC_VECTORS_REQUIRED").as_deref() == Ok("1") {
        panic!("{msg}");
    }
    eprintln!("SKIPPED: {msg}");
    None
}

/// One CSV: a header of column names, then numeric rows. `NaN`, `Inf` and
/// `-Inf` are accepted. Values are kept as f64, which holds every f32, the
/// f64 latitude/longitude, and `t_us` exactly (below 2^53).
pub struct Table {
    name: String,
    cols: BTreeMap<String, usize>,
    rows: Vec<Vec<f64>>,
}

impl Table {
    pub fn load(path: &Path) -> Table {
        let text = std::fs::read_to_string(path)
            .unwrap_or_else(|e| panic!("reading {}: {e}", path.display()));
        let mut lines = text.lines().filter(|l| !l.trim().is_empty());
        let header = lines.next().unwrap_or_else(|| panic!("{} is empty", path.display()));
        let cols: BTreeMap<String, usize> = header
            .split(',')
            .enumerate()
            .map(|(i, c)| (c.trim().trim_matches('"').to_string(), i))
            .collect();
        let rows = lines
            .enumerate()
            .map(|(r, line)| {
                line.split(',')
                    .map(|v| parse(v.trim()).unwrap_or_else(|| {
                        panic!("{} row {}: bad number {v:?}", path.display(), r + 1)
                    }))
                    .collect::<Vec<f64>>()
            })
            .collect::<Vec<_>>();
        for (r, row) in rows.iter().enumerate() {
            assert_eq!(row.len(), cols.len(), "{} row {}: wrong column count", path.display(), r + 1);
        }
        Table {
            name: path.file_name().unwrap().to_string_lossy().into_owned(),
            cols,
            rows,
        }
    }

    pub fn len(&self) -> usize {
        self.rows.len()
    }

    pub fn is_empty(&self) -> bool {
        self.rows.is_empty()
    }

    pub fn name(&self) -> &str {
        &self.name
    }

    /// Row `row`, all columns in file order.
    pub fn row(&self, row: usize) -> &[f64] {
        &self.rows[row]
    }

    /// Column names in file order.
    pub fn columns(&self) -> Vec<&str> {
        let mut v: Vec<(&str, usize)> = self.cols.iter().map(|(k, &i)| (k.as_str(), i)).collect();
        v.sort_by_key(|&(_, i)| i);
        v.into_iter().map(|(k, _)| k).collect()
    }

    pub fn has(&self, col: &str) -> bool {
        self.cols.contains_key(col)
    }

    fn idx(&self, col: &str) -> usize {
        *self
            .cols
            .get(col)
            .unwrap_or_else(|| panic!("{}: no column {col:?}", self.name))
    }

    pub fn f64(&self, row: usize, col: &str) -> f64 {
        self.rows[row][self.idx(col)]
    }

    pub fn f32(&self, row: usize, col: &str) -> f32 {
        self.f64(row, col) as f32
    }

    pub fn u64(&self, row: usize, col: &str) -> u64 {
        self.f64(row, col) as u64
    }

    pub fn u32(&self, row: usize, col: &str) -> u32 {
        self.f64(row, col) as u32
    }

    pub fn u16(&self, row: usize, col: &str) -> u16 {
        self.f64(row, col) as u16
    }

    pub fn u8(&self, row: usize, col: &str) -> u8 {
        self.f64(row, col) as u8
    }

    pub fn bool(&self, row: usize, col: &str) -> bool {
        self.f64(row, col) != 0.0
    }

    /// `<field>_0 .. <field>_{N-1}` as f32.
    pub fn arr<const N: usize>(&self, row: usize, field: &str) -> [f32; N] {
        core::array::from_fn(|i| self.f32(row, &format!("{field}_{i}")))
    }

    /// `<field>_0 .. <field>_{N-1}` as bool.
    pub fn bools<const N: usize>(&self, row: usize, field: &str) -> [bool; N] {
        core::array::from_fn(|i| self.bool(row, &format!("{field}_{i}")))
    }
}

fn parse(v: &str) -> Option<f64> {
    match v {
        "NaN" | "nan" => Some(f64::NAN),
        "Inf" | "inf" => Some(f64::INFINITY),
        "-Inf" | "-inf" => Some(f64::NEG_INFINITY),
        _ => v.parse().ok(),
    }
}

/// A params JSON (`<run>_<x>_params.json`): the MATLAB parameter struct as
/// doubles, booleans as 0/1, matrices as arrays of rows.
pub struct Params {
    name: String,
    v: serde_json::Value,
}

impl Params {
    pub fn load(path: &Path) -> Params {
        let text = std::fs::read_to_string(path)
            .unwrap_or_else(|e| panic!("reading {}: {e}", path.display()));
        Params {
            name: path.file_name().unwrap().to_string_lossy().into_owned(),
            v: serde_json::from_str(&text)
                .unwrap_or_else(|e| panic!("parsing {}: {e}", path.display())),
        }
    }

    pub fn has(&self, key: &str) -> bool {
        self.v.get(key).is_some()
    }

    /// A nested parameter struct (`cfg.est` in a whole-chain params file).
    pub fn sub(&self, key: &str) -> Params {
        Params {
            name: format!("{}.{key}", self.name),
            v: self.get(key).clone(),
        }
    }

    fn get(&self, key: &str) -> &serde_json::Value {
        self.v
            .get(key)
            .unwrap_or_else(|| panic!("{}: no parameter {key:?}", self.name))
    }

    /// Every number in `key`, flattened in row order (a scalar gives one).
    pub fn nums(&self, key: &str) -> Vec<f64> {
        let mut out = Vec::new();
        flatten(self.get(key), &mut out, &self.name, key);
        out
    }

    pub fn f64(&self, key: &str) -> f64 {
        let n = self.nums(key);
        assert_eq!(n.len(), 1, "{}: {key} is not a scalar", self.name);
        n[0]
    }

    pub fn f32(&self, key: &str) -> f32 {
        self.f64(key) as f32
    }

    pub fn bool(&self, key: &str) -> bool {
        self.f64(key) != 0.0
    }

    pub fn u8(&self, key: &str) -> u8 {
        self.f64(key) as u8
    }

    pub fn arr<const N: usize>(&self, key: &str) -> [f32; N] {
        let n = self.nums(key);
        assert_eq!(n.len(), N, "{}: {key} has {} values, expected {N}", self.name, n.len());
        core::array::from_fn(|i| n[i] as f32)
    }

    /// Top-level keys (to check that a Rust struct covers every parameter).
    pub fn keys(&self) -> Vec<String> {
        self.v
            .as_object()
            .map(|o| o.keys().cloned().collect())
            .unwrap_or_default()
    }
}

fn flatten(v: &serde_json::Value, out: &mut Vec<f64>, file: &str, key: &str) {
    match v {
        serde_json::Value::Number(n) => out.push(n.as_f64().unwrap()),
        serde_json::Value::Bool(b) => out.push(if *b { 1.0 } else { 0.0 }),
        serde_json::Value::Null => out.push(f64::NAN),
        serde_json::Value::String(s) => out.push(
            parse(s).unwrap_or_else(|| panic!("{file}: {key} has a non-numeric string {s:?}")),
        ),
        serde_json::Value::Array(a) => a.iter().for_each(|x| flatten(x, out, file, key)),
        serde_json::Value::Object(_) => panic!("{file}: {key} is a struct"),
    }
}

/// Tolerance for one comparison: passes when
/// `|got - want| <= abs + rel * |want|`, or both are NaN, or both are the
/// same infinity.
#[derive(Clone, Copy, Debug)]
pub struct Tol {
    pub abs: f64,
    pub rel: f64,
}

impl Tol {
    pub const EXACT: Tol = Tol { abs: 0.0, rel: 0.0 };

    pub const fn new(abs: f64, rel: f64) -> Tol {
        Tol { abs, rel }
    }

    fn ok(&self, got: f64, want: f64) -> bool {
        if want.is_nan() || got.is_nan() {
            return want.is_nan() && got.is_nan();
        }
        if want.is_infinite() || got.is_infinite() {
            return got == want;
        }
        (got - want).abs() <= self.abs + self.rel * want.abs()
    }
}

#[derive(Default)]
struct ColStat {
    n: usize,
    fails: usize,
    first_fail: Option<(usize, f64, f64)>,
    worst: Option<(usize, f64, f64, f64)>,
}

/// Collects comparisons per column; [`Checker::finish`] panics with a table
/// of every failing column.
pub struct Checker {
    what: String,
    cols: BTreeMap<String, ColStat>,
    order: Vec<String>,
}

impl Checker {
    pub fn new(what: &str) -> Checker {
        Checker {
            what: what.to_string(),
            cols: BTreeMap::new(),
            order: Vec::new(),
        }
    }

    /// Compare `got` against column `col` of `want` at `row`, an f32 (or
    /// small integer or boolean) field: the expected value is rounded to f32
    /// first, as the CSV's 9 significant digits are meant to be read.
    pub fn check(&mut self, want: &Table, row: usize, col: &str, got: f64, tol: Tol) {
        let w = want.f32(row, col) as f64;
        self.value(row, col, got, w, tol);
    }

    /// Like [`Checker::check`] for an f64 or u64 field (`lat_rad`, `t_us`):
    /// no rounding to f32.
    pub fn check_f64(&mut self, want: &Table, row: usize, col: &str, got: f64, tol: Tol) {
        let w = want.f64(row, col);
        self.value(row, col, got, w, tol);
    }

    /// Compare `got[i]` against `<field>_i`.
    pub fn check_arr(&mut self, want: &Table, row: usize, field: &str, got: &[f32], tol: Tol) {
        for (i, g) in got.iter().enumerate() {
            self.check(want, row, &format!("{field}_{i}"), *g as f64, tol);
        }
    }

    /// Compare two values directly.
    pub fn value(&mut self, row: usize, col: &str, got: f64, want: f64, tol: Tol) {
        if !self.cols.contains_key(col) {
            self.order.push(col.to_string());
        }
        let s = self.cols.entry(col.to_string()).or_default();
        s.n += 1;
        let err = if got.is_nan() && want.is_nan() { 0.0 } else { (got - want).abs() };
        if !tol.ok(got, want) {
            s.fails += 1;
            if s.first_fail.is_none() {
                s.first_fail = Some((row, got, want));
            }
        }
        let worse = match s.worst {
            None => true,
            Some((_, e, _, _)) => err > e || (err.is_nan() && !e.is_nan()),
        };
        if worse {
            s.worst = Some((row, err, got, want));
        }
    }

    /// Worst absolute error seen in `col` (0 if never compared).
    pub fn worst(&self, col: &str) -> f64 {
        self.cols
            .get(col)
            .and_then(|s| s.worst.map(|w| w.1))
            .unwrap_or(0.0)
    }

    /// One line per column: worst error and where.
    pub fn report(&self) -> String {
        let mut out = String::new();
        for c in &self.order {
            let s = &self.cols[c];
            let (wr, we, wg, ww) = s.worst.unwrap_or((0, 0.0, 0.0, 0.0));
            let _ = write!(
                out,
                "  {c:<22} worst {we:.3e} at row {wr} (got {wg:.9e}, want {ww:.9e})",
            );
            if let Some((r, g, w)) = s.first_fail {
                let _ = write!(out, "  FAIL {}/{} rows, first at row {r} (got {g:.9e}, want {w:.9e})", s.fails, s.n);
            }
            out.push('\n');
        }
        out
    }

    /// Panic if any comparison failed; print the report either way.
    pub fn finish(self) {
        let report = self.report();
        let failed = self.cols.values().any(|s| s.fails > 0);
        println!("{}:\n{}", self.what, report);
        assert!(!failed, "{} does not match the model:\n{}", self.what, report);
    }
}
