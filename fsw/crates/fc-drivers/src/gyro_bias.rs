//! Boot-time static gyro bias (FW-1 WP4): average the gyro while the vehicle
//! sits still, restart if it moves. Kept in RAM: a fresh
//! value beats a stored one, so it isn't among the stored calibration
//! (`cal.*`). The estimator tracks the remaining (dynamic) bias, per ICD-001.

use fc_msgs::Vec3;

pub struct GyroBias {
    needed: u32,
    max_spread: f32,
    n: u32,
    sum: [f32; 3],
    min: Vec3,
    max: Vec3,
    restarts: u32,
    result: Option<Vec3>,
}

impl GyroBias {
    /// `samples`: how many to average (1000 = 1 s at 1 kHz).
    /// `max_spread_radps`: largest peak-to-peak on any axis still counted as
    /// "not moving". Gyro noise is a few mrad/s, a hand holding the board is
    /// tens of mrad/s.
    pub const fn new(samples: u32, max_spread_radps: f32) -> Self {
        Self {
            needed: samples,
            max_spread: max_spread_radps,
            n: 0,
            sum: [0.0; 3],
            min: [f32::MAX; 3],
            max: [f32::MIN; 3],
            restarts: 0,
            result: None,
        }
    }

    /// Feed one gyro reading (rad/s, body frame, bias not removed). Returns
    /// the bias once it is known; later calls keep returning it.
    pub fn add(&mut self, gyro: Vec3) -> Option<Vec3> {
        if self.result.is_some() {
            return self.result;
        }
        for (i, g) in gyro.into_iter().enumerate() {
            self.sum[i] += g;
            self.min[i] = self.min[i].min(g);
            self.max[i] = self.max[i].max(g);
        }
        self.n += 1;
        if (0..3).any(|i| self.max[i] - self.min[i] > self.max_spread) {
            self.restart();
            return None;
        }
        if self.n >= self.needed {
            let n = self.n as f32;
            self.result = Some(self.sum.map(|s| s / n));
        }
        self.result
    }

    fn restart(&mut self) {
        *self = Self {
            restarts: self.restarts + 1,
            ..Self::new(self.needed, self.max_spread)
        };
    }

    pub fn bias(&self) -> Option<Vec3> {
        self.result
    }

    /// Times the board moved during calibration.
    pub fn restarts(&self) -> u32 {
        self.restarts
    }
}
