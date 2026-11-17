//! Decimating a topic for the engineering link (FW-2 WP5).
//!
//! The link sends every `n`th message of a topic. A subscriber can miss
//! messages (the bus keeps only the newest), so the decimator counts by the
//! topic's own sequence, missed ones included: the phase doesn't drift when
//! the link falls behind, and a missed message only counts as lost if it was
//! one the link would have sent.

/// Every `n`th message of a topic.
#[derive(Clone, Copy, Debug)]
pub struct Decimator {
    n: u64,
    /// Messages seen on the topic so far, missed ones included.
    count: u64,
}

/// What to do with the message just received.
#[derive(Clone, Copy, Debug, PartialEq, Eq)]
pub struct Decision {
    /// Send this message.
    pub send: bool,
    /// Messages the link wanted but never saw (missed on the bus).
    pub lost: u32,
}

impl Decimator {
    /// Send every `n`th message; `n` = 1 sends all. `n` = 0 is taken as 1.
    pub const fn new(n: u32) -> Self {
        Self {
            n: if n == 0 { 1 } else { n as u64 },
            count: 0,
        }
    }

    /// A message arrived; `missed` is the bus's count of messages skipped
    /// before it (`Update::missed`). The first message is always sent.
    pub fn on_message(&mut self, missed: u32) -> Decision {
        let before = self.count;
        self.count += 1 + u64::from(missed);
        // Wanted messages are those with index % n == 0 (0-based). Count them
        // in before..count, i.e. among the skipped ones and this one.
        let wanted = self.count.div_ceil(self.n) - before.div_ceil(self.n);
        if wanted == 0 {
            Decision {
                send: false,
                lost: 0,
            }
        } else {
            // This message stands in for the newest wanted one.
            Decision {
                send: true,
                lost: (wanted - 1) as u32,
            }
        }
    }
}
