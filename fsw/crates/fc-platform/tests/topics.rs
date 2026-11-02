//! Host tests for the topic bus: latest-value semantics, missed counts,
//! subscriber slots, waking, and publishing from another thread.

use core::pin::pin;
use embassy_futures::{block_on, poll_once};
use fc_msgs::ImuSample;
use fc_platform::{slots, Bus, Topic, Update};

fn imu(t_us: u64) -> ImuSample {
    ImuSample {
        t_us,
        valid: true,
        ..Default::default()
    }
}

#[test]
fn bus_is_a_static() {
    static BUS: Bus = Bus::new();
    assert!(BUS.imu.latest().is_none());
    BUS.imu.publish(imu(1));
    assert_eq!(BUS.imu.latest(), Some(imu(1)));
    assert!(BUS.gps.latest().is_none(), "topics are independent");
}

#[test]
fn latest_and_published_count() {
    let t: Topic<u32, 1> = Topic::new();
    assert_eq!(t.latest(), None);
    assert_eq!(t.published(), 0);
    for v in 10..15 {
        t.publish(v);
    }
    assert_eq!(t.latest(), Some(14));
    assert_eq!(t.published(), 5);
}

#[test]
fn first_next_returns_current_value() {
    let t: Topic<u32, 1> = Topic::new();
    t.publish(7);
    t.publish(8);
    let mut s = t.subscribe().unwrap();
    // Values from before subscribing aren't counted as missed.
    assert_eq!(s.try_next(), Some(Update { msg: 8, missed: 0 }));
    assert_eq!(s.try_next(), None, "nothing new yet");
}

#[test]
fn slow_subscriber_gets_newest_and_missed_count() {
    let t: Topic<u32, 2> = Topic::new();
    let mut fast = t.subscribe().unwrap();
    let mut slow = t.subscribe().unwrap();

    t.publish(1);
    assert_eq!(fast.try_next(), Some(Update { msg: 1, missed: 0 }));
    assert_eq!(slow.try_next(), Some(Update { msg: 1, missed: 0 }));

    for v in 2..=5 {
        t.publish(v);
        assert_eq!(fast.try_next(), Some(Update { msg: v, missed: 0 }));
    }
    // 2, 3, 4 were overwritten before `slow` looked.
    assert_eq!(slow.try_next(), Some(Update { msg: 5, missed: 3 }));
}

#[test]
fn subscriber_slots_are_limited_and_freed_on_drop() {
    let t: Topic<u32, 2> = Topic::new();
    let a = t.subscribe().unwrap();
    let _b = t.subscribe().unwrap();
    assert!(t.subscribe().is_none(), "only 2 slots");
    drop(a);
    assert!(t.subscribe().is_some(), "slot freed");
    // latest() needs no slot.
    t.publish(3);
    assert_eq!(t.latest(), Some(3));
}

#[test]
fn bus_slot_counts() {
    static BUS: Bus = Bus::new();
    let subs: Vec<_> = (0..slots::IMU)
        .map(|_| BUS.imu.subscribe().unwrap())
        .collect();
    assert!(BUS.imu.subscribe().is_none());
    assert_eq!(subs.len(), 4);
}

#[test]
fn next_waits_until_publish() {
    let t: Topic<u32, 1> = Topic::new();
    let mut s = t.subscribe().unwrap();
    {
        let mut fut = pin!(s.next());
        assert!(poll_once(fut.as_mut()).is_pending(), "nothing published");
        t.publish(42);
        assert_eq!(block_on(fut), Update { msg: 42, missed: 0 });
    }
    let mut fut = pin!(s.next());
    assert!(poll_once(fut.as_mut()).is_pending(), "already seen 42");
}

#[test]
fn publish_from_another_thread_accounts_for_every_value() {
    const N: u64 = 20_000;
    static BUS: Bus = Bus::new();
    let mut sub = BUS.imu.subscribe().unwrap();

    let producer = std::thread::spawn(|| {
        for t in 0..N {
            BUS.imu.publish(imu(t));
            if t % 64 == 0 {
                std::thread::yield_now();
            }
        }
    });

    let (mut seen, mut missed) = (0u64, 0u64);
    let (mut first_t, mut last_t) = (None::<u64>, None::<u64>);
    block_on(async {
        loop {
            let u = sub.next().await;
            if let Some(prev) = last_t {
                assert!(u.msg.t_us > prev, "values arrive in order");
                assert_eq!(u.msg.t_us - prev - 1, u64::from(u.missed));
            }
            first_t.get_or_insert(u.msg.t_us);
            last_t = Some(u.msg.t_us);
            seen += 1;
            missed += u64::from(u.missed);
            if u.msg.t_us == N - 1 {
                break;
            }
        }
    });
    producer.join().unwrap();

    // Every value from the first one this subscriber saw to the last was
    // either delivered or counted as missed: none vanish silently.
    assert_eq!(first_t.unwrap() + seen + missed, N);
    assert_eq!(BUS.imu.published(), N as u32);
}
