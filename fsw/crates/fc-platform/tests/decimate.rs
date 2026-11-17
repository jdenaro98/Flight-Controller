use fc_platform::decimate::{Decimator, Decision};

const SEND: Decision = Decision {
    send: true,
    lost: 0,
};
const SKIP: Decision = Decision {
    send: false,
    lost: 0,
};

#[test]
fn every_message_when_n_is_1() {
    let mut d = Decimator::new(1);
    for _ in 0..5 {
        assert_eq!(d.on_message(0), SEND);
    }
    // Two missed on the bus: both were wanted, so both are lost.
    assert_eq!(
        d.on_message(2),
        Decision {
            send: true,
            lost: 2
        }
    );
}

#[test]
fn every_fourth() {
    let mut d = Decimator::new(4);
    let got: Vec<bool> = (0..9).map(|_| d.on_message(0).send).collect();
    assert_eq!(
        got,
        [true, false, false, false, true, false, false, false, true]
    );
}

#[test]
fn a_missed_message_keeps_the_phase() {
    let mut d = Decimator::new(4);
    assert_eq!(d.on_message(0), SEND); // 0
    assert_eq!(d.on_message(0), SKIP); // 1
                                       assert_eq!(d.on_message(1), SKIP); // 3 (2 missed, not wanted)
    assert_eq!(d.on_message(0), SEND); // 4
                                       // 5..=8 missed (8 was wanted), this is 9: sent in place of 8.
    assert_eq!(d.on_message(4), SEND);
    assert_eq!(d.on_message(0), SKIP); // 10
    assert_eq!(d.on_message(0), SKIP); // 11
    assert_eq!(d.on_message(0), SEND); // 12
}

#[test]
fn a_long_stall_counts_the_wanted_ones_lost() {
    let mut d = Decimator::new(4);
    assert_eq!(d.on_message(0), SEND); // 0
                                       // 1..=12 missed (4, 8, 12 wanted), this is 13: sent for 12, 4 and 8 lost.
    assert_eq!(
        d.on_message(12),
        Decision {
            send: true,
            lost: 2
        }
    );
}

#[test]
fn zero_means_one() {
    let mut d = Decimator::new(0);
    assert_eq!(d.on_message(0), SEND);
    assert_eq!(d.on_message(0), SEND);
}
