//! Timing instrumentation (FW-1 WP8), all on the DWT cycle counter (`CYCCNT`,
//! at the core clock; wraps every 19.9 s at 216 MHz, 8.3 s at 520 MHz).
//!
//! - [`ImuEdgeStamp`] runs first in the IMU line's EXTI interrupt, before embassy's
//!   own handler, and stores `CYCCNT` when the IMU's INT1 line fired. The
//!   IMU task uses it to measure edge → wake and edge → publish latency and to
//!   date each sample at the edge rather than at the wake.
//! - The executor trace hooks (`embassy-executor` feature `trace`) count the
//!   cycles each executor spends polling, which gives the CPU load. Nested
//!   polls (the IMU executor preempting the busy thread executor) count once.
//!   Interrupt handlers that run while both executors are idle (EXTI, DMA,
//!   time driver) are not counted; they are tens of cycles each, so the load
//!   is a lower bound by well under 1 %.

use core::cell::Cell;
use core::sync::atomic::{AtomicU32, Ordering};
use cortex_m::interrupt::Mutex;
use cortex_m::peripheral::scb::VectActive;
use cortex_m::peripheral::{DCB, DWT, SCB};
use embassy_stm32::interrupt::typelevel;
use embassy_stm32::pac::EXTI;
use fc_platform::timing::Busy;

/// Core clock, the rate `CYCCNT` counts at.
pub use crate::chip::CPU_HZ;
const CYCLES_PER_US: u32 = CPU_HZ / 1_000_000;

/// Start the cycle counter. Call once at boot, before the executors start.
pub fn init(dcb: &mut DCB, dwt: &mut DWT) {
    dcb.enable_trace();
    DWT::unlock(); // Cortex-M7: the DWT is write-locked after reset
    dwt.enable_cycle_counter();
}

/// Current `CYCCNT`.
#[inline(always)]
pub fn now() -> u32 {
    DWT::cycle_count()
}

/// Whole µs in `cycles`, rounded down.
#[inline]
pub fn cycles_to_us(cycles: u32) -> u32 {
    cycles / CYCLES_PER_US
}

static IMU_EDGE_CYCLES: AtomicU32 = AtomicU32::new(0);
static IMU_EDGE_COUNT: AtomicU32 = AtomicU32::new(0);

/// The last IMU INT1 edge: (how many edges so far, `CYCCNT` at that edge).
/// A count that hasn't moved since the previous call means no new edge was
/// stamped.
pub fn imu_edge() -> (u32, u32) {
    let n = IMU_EDGE_COUNT.load(Ordering::Acquire);
    (n, IMU_EDGE_CYCLES.load(Ordering::Relaxed))
}

/// Stamps the IMU's INT1 edges; `LINE` is INT1's EXTI line. The board binds it
/// ahead of embassy's EXTI handler on the same vector, so the line's pending
/// bit is still set when it runs. Other lines on the vector (GPS PPS) are
/// ignored here.
pub struct ImuEdgeStamp<const LINE: u8>;

impl<const LINE: u8, I: typelevel::Interrupt> typelevel::Handler<I> for ImuEdgeStamp<LINE> {
    unsafe fn on_interrupt() {
        let t = DWT::cycle_count();
        if EXTI.pr(0).read().0 & (1 << LINE) != 0 {
            IMU_EDGE_CYCLES.store(t, Ordering::Relaxed);
            IMU_EDGE_COUNT.fetch_add(1, Ordering::Release);
        }
    }
}

/// Anything busy (either executor polling).
static BUSY_ALL: Mutex<Cell<Busy>> = Mutex::new(Cell::new(Busy::new()));
/// The IMU executor polling (it runs in the CEC interrupt).
static BUSY_IMU: Mutex<Cell<Busy>> = Mutex::new(Cell::new(Busy::new()));

fn in_interrupt() -> bool {
    SCB::vect_active() != VectActive::ThreadMode
}

fn update(f: impl Fn(&mut Busy, u32)) {
    let t = DWT::cycle_count();
    let imu = in_interrupt();
    cortex_m::interrupt::free(|cs| {
        let all = BUSY_ALL.borrow(cs);
        let mut b = all.get();
        f(&mut b, t);
        all.set(b);
        if imu {
            let c = BUSY_IMU.borrow(cs);
            let mut b = c.get();
            f(&mut b, t);
            c.set(b);
        }
    });
}

/// Busy cycles since the last call: (anything busy, IMU executor busy).
pub fn take_busy() -> (u32, u32) {
    let t = DWT::cycle_count();
    cortex_m::interrupt::free(|cs| {
        let all = BUSY_ALL.borrow(cs);
        let imu = BUSY_IMU.borrow(cs);
        let (mut a, mut i) = (all.get(), imu.get());
        let r = (a.take(t), i.take(t));
        all.set(a);
        imu.set(i);
        r
    })
}

// embassy-executor `trace` hooks. Only poll start and idle are used.

#[no_mangle]
fn _embassy_trace_poll_start(_executor_id: u32) {
    update(|b, t| b.start(t));
}

#[no_mangle]
fn _embassy_trace_executor_idle(_executor_id: u32) {
    update(|b, t| b.stop(t));
}

#[no_mangle]
fn _embassy_trace_task_new(_executor_id: u32, _task_id: u32) {}

#[no_mangle]
fn _embassy_trace_task_end(_executor_id: u32, _task_id: u32) {}

#[no_mangle]
fn _embassy_trace_task_exec_begin(_executor_id: u32, _task_id: u32) {}

#[no_mangle]
fn _embassy_trace_task_exec_end(_executor_id: u32, _task_id: u32) {}

#[no_mangle]
fn _embassy_trace_task_ready_begin(_executor_id: u32, _task_id: u32) {}
