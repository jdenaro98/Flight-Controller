//! ICD-007 engineering link: messages about the link itself.

use crate::TimeUs;
use postcard::experimental::max_size::MaxSize;
use serde::{Deserialize, Serialize};

/// Link health from the board, 1 Hz. Counters are cumulative since boot and
/// wrap at 2^32, so the PC computes per-second rates from differences.
#[derive(Clone, Copy, Debug, Default, PartialEq, Serialize, Deserialize, MaxSize)]
#[cfg_attr(feature = "defmt", derive(defmt::Format))]
pub struct LinkStatus {
    pub t_us: TimeUs,
    /// Frames handed to the UART, this one excluded.
    pub frames_sent: u32,
    /// `ImuSample`s published on the bus that the link never sent, because
    /// the link was busy when the next one replaced it.
    pub imu_missed: u32,
    /// Frames that failed to encode or to send.
    pub tx_errors: u32,
}
