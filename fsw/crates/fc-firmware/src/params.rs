//! Stored parameters (M7, ICD-005 "Storage", ICD-007 "Parameters").
//!
//! At boot [`load`] reads the last saved set from the two flash sectors that
//! `memory.x` reserves and lays it over this board's defaults; `main` hands
//! the result to the drivers and the control task. After that
//! [`param_task`] (thread mode) answers the PC: `uplink.rs` puts the requests
//! in [`REQUESTS`], the link task sends what comes out of [`REPLIES`] when it
//! has nothing more urgent. The rules (what may change when) are in
//! `fc_core::param_server`.
//!
//! **Applying.** The control task owns the flight core, so a checked set goes
//! to it through [`take_pending`], and it swaps the set in between two steps,
//! only while disarmed.
//!
//! **Saving.** The code runs from the same flash bank it writes to, so the
//! CPU stalls while a word is programmed (~16 µs, 100 µs at worst). A save is
//! some hundred bytes, one word at a time with interrupts on, so the control
//! loop keeps running with a little more jitter; still, nothing is written
//! while armed, and [`HOLD`] keeps the gate from arming meanwhile. Erasing a
//! sector stalls the CPU for a second or more, far beyond the watchdog, so it
//! only happens in [`load`], before the watchdog and the executors start.
//!
//! **D-cache.** The flash is cached, and writing it doesn't update the cache.
//! [`ParamFlash`] therefore drops the cache lines before every read, or a
//! save would be checked against what was there before.
//!
//! The H723 has no storage yet (`chip/h723.rs`). HIL builds have none either: what is in flash belongs to the real vehicle.
//! They start from the simulator's quad and `fc-hil` uploads the rest.

use crate::board::{self, BoardConfig};
use crate::{chip, motors};
use core::cell::RefCell;
use core::sync::atomic::{AtomicBool, Ordering};
use defmt::{error, info, warn};
use embassy_stm32::flash::{Blocking, Flash};
use embassy_stm32::peripherals::FLASH;
use embassy_stm32::Peri;
use embassy_sync::blocking_mutex::raw::CriticalSectionRawMutex;
use embassy_sync::blocking_mutex::Mutex;
use embassy_sync::channel::Channel;
use embassy_sync::signal::Signal;
use embassy_time::{with_timeout, Duration, Instant, Timer};
use embedded_storage::nor_flash::{ErrorType, NorFlash, ReadNorFlash};
use fc_core::param_server::{ack, ParamServer, ServerConfig, Todo};
use fc_msgs::{
    ParamAck, ParamCommand, ParamInfo, ParamRequest, ParamResult, ParamStatus, ParamValue,
    ParamWrite,
};
use fc_params::store::{Loaded, Store, StoreError};
use fc_params::table::Limits;
use fc_params::VehicleParams;

/// A parameter frame from the PC.
#[derive(Clone, Copy)]
pub enum Request {
    Read(ParamRequest),
    Write(ParamWrite),
    Command(ParamCommand),
}

/// An answer for the link task to send.
#[derive(Clone, Copy)]
pub enum Reply {
    Status(ParamStatus),
    Info(ParamInfo),
    Value(ParamValue),
    Ack(ParamAck),
}

pub static REQUESTS: Channel<CriticalSectionRawMutex, Request, 8> = Channel::new();
/// Short on purpose: [`param_task`] waits here for the link, so a long
/// listing only uses what the link has left over.
pub static REPLIES: Channel<CriticalSectionRawMutex, Reply, 2> = Channel::new();

/// The gate must not arm: a save is running, or the boot couldn't use
/// everything stored. Read by the control task before every step.
pub static HOLD: AtomicBool = AtomicBool::new(false);
/// The gate or mode logic is armed. Written by the control task after every
/// step. It preempts thread mode, so once [`HOLD`] is set and this reads
/// false, the gate can't arm behind [`param_task`]'s back.
pub static ARMED: AtomicBool = AtomicBool::new(false);

/// A checked set on its way to the control task.
static PENDING: Mutex<CriticalSectionRawMutex, RefCell<Option<VehicleParams>>> =
    Mutex::new(RefCell::new(None));
/// Set together with [`PENDING`], so the control task's check costs one load.
static IS_PENDING: AtomicBool = AtomicBool::new(false);
/// The control task's answer: whether it runs on the new set.
static APPLIED: Signal<CriticalSectionRawMutex, bool> = Signal::new();

/// The control task looks for a new set every step, or every 5 ms without an
/// IMU.
const APPLY_TIMEOUT: Duration = Duration::from_millis(100);
/// Time for the ack to leave before a reboot.
const REBOOT_DELAY: Duration = Duration::from_millis(100);

const CONFIG: ServerConfig = ServerConfig {
    limits: Limits {
        // The simulated vehicle isn't limited by this board's outputs.
        outputs: if cfg!(feature = "hil") {
            fc_params::alloc::MAX_MOTORS as u8
        } else {
            motors::OUTPUTS as u8
        },
        // A real vehicle takes home from GPS.
        fixed_home: cfg!(feature = "hil"),
    },
    storage: chip::PARAM_STORAGE && !cfg!(feature = "hil"),
    no_reboot: cfg!(feature = "hil"),
};

/// What this firmware flies with nothing stored: the model defaults (7"
/// quad-X placeholders) with the board's wiring and sensor mounting and
/// `radio.toml`. HIL builds take the simulated vehicle's instead, radio
/// layout included: the sticks come from the sim's mission script.
fn defaults(config: &BoardConfig) -> VehicleParams {
    let mut p = VehicleParams::default();
    p.board.rot_b_brd = config.rot_b_brd as u8;
    p.board.imu_rot = config.imu_rot as u8;
    p.board.mag_rot = config.mag_rot as u8;
    for (to, from) in p.esc.motor_map.iter_mut().zip(config.motor_map) {
        *to = from;
    }
    if cfg!(feature = "hil") {
        p.core = fc_params::CoreParams::hil_quad_x_7in();
    } else {
        p.core.ml.rc_map = board::RC_MAP;
        p.core.ml.mode_slots = board::MODE_SLOTS;
        p.core.ml.nav_slots = board::NAV_SLOTS;
    }
    p
}

/// What [`param_task`] works on.
pub struct Params {
    server: ParamServer,
    store: Option<Store<ParamFlash>>,
}

impl Params {
    /// What the drivers and the control task start with.
    pub fn in_use(&self) -> VehicleParams {
        self.server.in_use()
    }
}

/// Read the stored set. Call before the watchdog and the executors start: it
/// may erase a sector.
pub fn load(flash: Peri<'static, FLASH>, config: &BoardConfig) -> Params {
    let defaults = defaults(config);
    let mut p = defaults;
    let (store, found) = if CONFIG.storage {
        open(flash, &mut p)
    } else {
        if cfg!(feature = "hil") {
            info!("params: HIL build, no storage, starting from the simulated quad");
        } else {
            warn!("params: no storage on this chip yet, changes are lost at reset");
        }
        (None, Loaded::default())
    };
    let server = ParamServer::new(CONFIG, defaults, p, found);
    HOLD.store(server.arming_blocked(), Ordering::SeqCst);
    if server.arming_blocked() {
        error!(
            "params: stored set not (fully) usable: {} taken, {} dropped, damaged {}. NOT ARMING until saved again (fc-link param status)",
            found.applied, found.skipped, found.damaged
        );
    } else if found.found {
        info!("params: {} changed values from flash", found.applied);
    } else {
        info!("params: nothing stored, defaults");
    }
    Params { server, store }
}

fn open(flash: Peri<'static, FLASH>, p: &mut VehicleParams) -> (Option<Store<ParamFlash>>, Loaded) {
    const NOT_READABLE: Loaded = Loaded {
        found: false,
        applied: 0,
        skipped: 0,
        damaged: true,
    };
    if !chip::param_flash_ok() {
        error!("params: flash is in dual-bank mode (option bit nDBANK = 0), expected single-bank");
        return (None, NOT_READABLE);
    }
    let flash = ParamFlash(Flash::new_blocking(flash));
    let mut store = match Store::open(flash, sectors(), SECTOR_SIZE) {
        Ok(s) => s,
        Err(_) => {
            error!("params: flash not readable");
            return (None, NOT_READABLE);
        }
    };
    match store.prepare() {
        Ok(true) => info!("params: freed a flash sector"),
        Ok(false) => {}
        // Saves still work until the current sector is full.
        Err(_) => warn!("params: could not erase the spare sector"),
    }
    let found = store.load(p).unwrap_or(NOT_READABLE);
    (Some(store), found)
}

/// One of the two sectors at the end of the flash (`memory.x`).
const SECTOR_SIZE: usize = chip::PARAM_SECTOR;

/// Their offsets in the flash, from the linker script.
fn sectors() -> [u32; 2] {
    extern "C" {
        static _params_start: u8;
        static _params_size: u8;
    }
    // Linker symbols: only their addresses mean something.
    let start = &raw const _params_start as u32 - embassy_stm32::flash::FLASH_BASE as u32;
    let size = &raw const _params_size as usize;
    defmt::assert_eq!(size, 2 * SECTOR_SIZE, "memory.x and params.rs disagree");
    [start, start + SECTOR_SIZE as u32]
}

/// The MCU's flash with cache-safe reads (see the module docs).
pub struct ParamFlash(Flash<'static, Blocking>);

impl ErrorType for ParamFlash {
    type Error = embassy_stm32::flash::Error;
}

impl ReadNorFlash for ParamFlash {
    const READ_SIZE: usize = 1;

    fn read(&mut self, offset: u32, bytes: &mut [u8]) -> Result<(), Self::Error> {
        let at = embassy_stm32::flash::FLASH_BASE + offset as usize;
        let line = at & !31;
        // SAFETY: invalidating can only lose data that was written to the
        // cache and not to memory yet. Nothing stores to flash through the
        // cache: it is write-through at most, and only this driver writes it.
        // SCB is only used for this operation, which has no state to share.
        unsafe {
            cortex_m::Peripherals::steal()
                .SCB
                .invalidate_dcache_by_address(line, at + bytes.len() - line);
        }
        self.0.blocking_read(offset, bytes)
    }

    fn capacity(&self) -> usize {
        embassy_stm32::flash::FLASH_SIZE
    }
}

impl NorFlash for ParamFlash {
    const WRITE_SIZE: usize = embassy_stm32::flash::WRITE_SIZE;
    const ERASE_SIZE: usize = SECTOR_SIZE;

    fn erase(&mut self, from: u32, to: u32) -> Result<(), Self::Error> {
        self.0.blocking_erase(from, to)
    }

    fn write(&mut self, offset: u32, bytes: &[u8]) -> Result<(), Self::Error> {
        self.0.blocking_write(offset, bytes)
    }
}

/// Control task: a new set to run on, if there is one. Answer with
/// [`answer`].
#[inline]
pub fn take_pending() -> Option<VehicleParams> {
    if !IS_PENDING.load(Ordering::Acquire) {
        return None;
    }
    IS_PENDING.store(false, Ordering::Release);
    PENDING.lock(|p| p.borrow_mut().take())
}

/// Control task: whether it took the set from [`take_pending`].
pub fn answer(applied: bool) {
    APPLIED.signal(applied);
}

/// Answers the PC's parameter frames. Thread mode.
#[embassy_executor::task]
pub async fn param_task(params: Params) {
    let Params {
        mut server,
        mut store,
    } = params;
    loop {
        match REQUESTS.receive().await {
            Request::Read(r) => read(&server, &r).await,
            Request::Write(w) => REPLIES.send(Reply::Ack(server.write(&w))).await,
            Request::Command(c) => {
                let armed = ARMED.load(Ordering::SeqCst);
                let answer = match server.command(&c, armed) {
                    Err(refusal) => refusal,
                    Ok(todo) => ack(c.op, run(todo, &mut server, &mut store).await),
                };
                log(&answer);
                REPLIES.send(Reply::Ack(answer)).await;
                status(&server).await;
                if c.op == ParamCommand::REBOOT && answer.result == ParamResult::Ok as u8 {
                    Timer::after(REBOOT_DELAY).await;
                    cortex_m::peripheral::SCB::sys_reset();
                }
            }
        }
    }
}

async fn status(server: &ParamServer) {
    let s = server.status(Instant::now().as_micros());
    REPLIES.send(Reply::Status(s)).await;
}

async fn read(server: &ParamServer, r: &ParamRequest) {
    let range = r.first..r.first.saturating_add(r.count);
    match r.what {
        ParamRequest::STATUS => status(server).await,
        ParamRequest::INFO => {
            for info in range.map_while(|i| server.info(i)) {
                REPLIES.send(Reply::Info(info)).await;
            }
        }
        ParamRequest::VALUES => {
            for i in range.take_while(|&i| server.value(i, 0).is_some()) {
                for v in (0..=u8::MAX).map_while(|e| server.value(i, e)) {
                    REPLIES.send(Reply::Value(v)).await;
                }
            }
        }
        _ => {}
    }
}

async fn run(
    todo: Todo,
    server: &mut ParamServer,
    store: &mut Option<Store<ParamFlash>>,
) -> ParamResult {
    match todo {
        Todo::Nothing => ParamResult::Ok,
        Todo::Apply => {
            let set = server.to_apply();
            APPLIED.reset();
            PENDING.lock(|p| *p.borrow_mut() = Some(set));
            IS_PENDING.store(true, Ordering::Release);
            match with_timeout(APPLY_TIMEOUT, APPLIED.wait()).await {
                Ok(true) => {
                    server.applied();
                    ParamResult::Ok
                }
                // It armed since the check above (the set itself was checked).
                Ok(false) => ParamResult::Armed,
                Err(_) => {
                    // Take the set back, unless it was taken just now.
                    IS_PENDING.store(false, Ordering::Release);
                    if PENDING.lock(|p| p.borrow_mut().take()).is_none()
                        && APPLIED.try_take() == Some(true)
                    {
                        server.applied();
                        return ParamResult::Ok;
                    }
                    ParamResult::Busy
                }
            }
        }
        Todo::Save => {
            let Some(store) = store else {
                return ParamResult::FlashError;
            };
            HOLD.store(true, Ordering::SeqCst);
            let result = if ARMED.load(Ordering::SeqCst) {
                ParamResult::Armed
            } else {
                match store.save(server.active(), server.defaults()) {
                    Ok(()) => {
                        server.saved();
                        ParamResult::Ok
                    }
                    Err(StoreError::Full) => ParamResult::FlashFull,
                    Err(StoreError::Flash | StoreError::Verify) => ParamResult::FlashError,
                }
            };
            HOLD.store(server.arming_blocked(), Ordering::SeqCst);
            result
        }
        Todo::Reboot => {
            // Held until the reset, so it can't arm in between.
            HOLD.store(true, Ordering::SeqCst);
            if ARMED.load(Ordering::SeqCst) {
                HOLD.store(server.arming_blocked(), Ordering::SeqCst);
                ParamResult::Armed
            } else {
                ParamResult::Ok
            }
        }
    }
}

fn log(a: &ParamAck) {
    let what = match a.op {
        ParamCommand::APPLY => "apply",
        ParamCommand::SAVE => "save",
        ParamCommand::DISCARD => "discard",
        ParamCommand::DEFAULTS => "defaults",
        ParamCommand::REBOOT => "reboot",
        _ => "unknown command",
    };
    match ParamResult::from_u8(a.result) {
        Some(ParamResult::Ok) => info!("params: {} done", what),
        Some(r) => warn!("params: {} refused: {}", what, r),
        None => {}
    }
}
