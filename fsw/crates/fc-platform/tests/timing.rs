//! Host tests for the WP8 timing statistics.

use fc_platform::timing::{cycles_to_us, percent, Busy, Periods, Window};

#[test]
fn window_min_max_mean_and_merge() {
    let mut w = Window::default();
    assert_eq!(w.mean(), 0.0);
    for v in [10, 30, 20] {
        w.add(v);
    }
    assert_eq!((w.n, w.min, w.max), (3, 10, 30));
    assert_eq!(w.mean(), 20.0);

    let mut total = Window::default();
    total.merge(&Window::default());
    assert_eq!(total, Window::default());
    total.merge(&w);
    assert_eq!(total, w);
    let mut w2 = Window::default();
    w2.add(5);
    w2.add(50);
    total.merge(&w2);
    assert_eq!((total.n, total.min, total.max, total.sum), (5, 5, 50, 115));
}

#[test]
fn periods_and_jitter_ignore_a_steady_offset() {
    let mut p = Periods::default();
    // 1022-cycle period (a clock 2 % slow), one late edge (+7) then back.
    let mut t = 0u32;
    for d in [1022, 1022, 1029, 1015, 1022] {
        p.event(t);
        t += d;
    }
    p.event(t);
    assert_eq!(p.period.n, 5);
    assert_eq!((p.period.min, p.period.max), (1015, 1029));
    // 1022 -> 1029 is +7, 1029 -> 1015 is -14, 1015 -> 1022 is +7.
    assert_eq!(p.worst_step, 14);
    assert_eq!(p.last_period(), Some(1022));
    p.restart();
    assert_eq!(p.last_period(), None);
}

#[test]
fn periods_survive_counter_wrap() {
    let mut p = Periods::default();
    p.event(u32::MAX - 499);
    p.event(500); // 1000 cycles later, across the wrap
    p.event(1500);
    assert_eq!((p.period.min, p.period.max), (1000, 1000));
    assert_eq!(p.worst_step, 0);
}

#[test]
fn restart_skips_the_gap_and_new_window_keeps_the_last_edge() {
    let mut p = Periods::default();
    p.event(0);
    p.event(1000);
    p.restart();
    p.event(50_000); // after a timeout: no 49_000 period
    p.event(51_000);
    assert_eq!((p.period.n, p.period.max), (2, 1000));
    p.new_window();
    p.event(52_000);
    assert_eq!((p.period.n, p.period.min), (1, 1000));
}

#[test]
fn busy_counts_nested_contexts_once() {
    let mut b = Busy::new();
    b.start(100); // thread executor wakes
    b.start(120); // interrupt executor preempts it
    b.stop(150);
    b.stop(200); // thread executor idle: 100 busy cycles
    b.start(300); // interrupt executor alone
    b.stop(310);
    assert_eq!(b.take(1000), 110);
    assert_eq!(b.take(2000), 0);
}

#[test]
fn busy_take_splits_an_open_period_and_wraps() {
    let mut b = Busy::new();
    b.start(u32::MAX - 9);
    assert_eq!(b.take(10), 20); // 10 before the wrap, 10 after
    b.stop(30);
    assert_eq!(b.take(40), 20);
    b.stop(50); // unpaired: ignored
    assert_eq!(b.take(60), 0);
}

#[test]
fn unit_conversions() {
    assert_eq!(cycles_to_us(520, 520_000_000), 1.0);
    assert_eq!(percent(1, 4), 25.0);
    assert_eq!(percent(1, 0), 0.0);
}
