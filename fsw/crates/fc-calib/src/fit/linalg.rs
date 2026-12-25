//! The little linear algebra the fits need.
#![allow(clippy::needless_range_loop)] // indices are the clearer notation here

pub type V3 = [f64; 3];
pub type M3 = [[f64; 3]; 3];

pub fn wide(m: &[[f32; 3]; 3]) -> M3 {
    m.map(|r| r.map(f64::from))
}

pub fn sub(a: V3, b: V3) -> V3 {
    [a[0] - b[0], a[1] - b[1], a[2] - b[2]]
}

pub fn dot(a: V3, b: V3) -> f64 {
    a[0] * b[0] + a[1] * b[1] + a[2] * b[2]
}

pub fn norm(a: V3) -> f64 {
    dot(a, a).sqrt()
}

pub fn apply(m: &M3, v: V3) -> V3 {
    m.map(|r| dot(r, v))
}

pub fn transpose(m: &M3) -> M3 {
    let mut out = [[0.0; 3]; 3];
    for i in 0..3 {
        for j in 0..3 {
            out[i][j] = m[j][i];
        }
    }
    out
}

pub fn mul(a: &M3, b: &M3) -> M3 {
    let bt = transpose(b);
    a.map(|r| bt.map(|c| dot(r, c)))
}

pub fn inverse(m: &M3) -> Option<M3> {
    let col = |i: usize| {
        let mut e = [0.0; 3];
        e[i] = 1.0;
        solve(*m, e)
    };
    Some(transpose(&[col(0)?, col(1)?, col(2)?]))
}

/// Solve `a · x = b` by Gaussian elimination with pivoting. `None` if `a` is
/// singular.
pub fn solve<const N: usize>(mut a: [[f64; N]; N], mut b: [f64; N]) -> Option<[f64; N]> {
    let scale = a.iter().flatten().fold(0.0f64, |m, x| m.max(x.abs()));
    for c in 0..N {
        let p = (c..N).max_by(|&i, &j| a[i][c].abs().total_cmp(&a[j][c].abs()))?;
        if a[p][c].abs() <= scale * 1e-12 {
            return None;
        }
        a.swap(c, p);
        b.swap(c, p);
        for r in c + 1..N {
            let f = a[r][c] / a[c][c];
            for k in c..N {
                a[r][k] -= f * a[c][k];
            }
            b[r] -= f * b[c];
        }
    }
    let mut x = [0.0; N];
    for r in (0..N).rev() {
        let known: f64 = (r + 1..N).map(|k| a[r][k] * x[k]).sum();
        x[r] = (b[r] - known) / a[r][r];
    }
    Some(x)
}

/// Eigenvalues and eigenvectors (columns) of a symmetric matrix (Jacobi).
pub fn eigen(mut a: M3) -> (V3, M3) {
    let mut v = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
    for _ in 0..50 {
        for (p, q) in [(0, 1), (0, 2), (1, 2)] {
            if a[p][q] == 0.0 {
                continue;
            }
            let theta = 0.5 * (2.0 * a[p][q]).atan2(a[q][q] - a[p][p]);
            let (s, c) = theta.sin_cos();
            let mut r = [[1.0, 0.0, 0.0], [0.0, 1.0, 0.0], [0.0, 0.0, 1.0]];
            r[p][p] = c;
            r[q][q] = c;
            r[p][q] = s;
            r[q][p] = -s;
            a = mul(&transpose(&r), &mul(&a, &r));
            v = mul(&v, &r);
        }
    }
    ([a[0][0], a[1][1], a[2][2]], v)
}

#[cfg(test)]
mod tests {
    use super::*;

    #[test]
    fn eigen_rebuilds_the_matrix() {
        let a = [[2.0, 0.3, -0.1], [0.3, 1.0, 0.2], [-0.1, 0.2, 0.5]];
        let (l, v) = eigen(a);
        let d = [[l[0], 0.0, 0.0], [0.0, l[1], 0.0], [0.0, 0.0, l[2]]];
        let back = mul(&v, &mul(&d, &transpose(&v)));
        for i in 0..3 {
            for j in 0..3 {
                assert!((back[i][j] - a[i][j]).abs() < 1e-12);
            }
        }
    }

    #[test]
    fn solve_pivots_and_spots_a_singular_matrix() {
        assert_eq!(
            solve([[0.0, 1.0], [2.0, 0.0]], [3.0, 4.0]),
            Some([2.0, 3.0])
        );
        assert_eq!(solve([[1.0, 2.0], [2.0, 4.0]], [1.0, 2.0]), None);
    }
}
