//! Hardware-timer Alarm 1 full-speed USB SOF generator.
//!
//! Emits 1.000 ms SOF packets directly from `TIMER_IRQ_1` (RP2040) or
//! `TIMER0_IRQ_1` (RP235x). This keeps SOF timing accurate even while software
//! runs heavy async workloads such as Bluetooth or logging.

use crate::pio_instance::UsbPioInstance;
use crate::ram;
use core::sync::atomic::{AtomicBool, AtomicU16, AtomicU32, Ordering};

const FRAME_INTERVAL_US: u32 = 1000;
const IRQ_TX_EOP_BIT: u8 = 1 << 0;
const TX_WAIT_TIMEOUT_US: u32 = 30;

static HW_SOF_ENABLED: AtomicBool = AtomicBool::new(false);
static SOF_ACTIVE: AtomicBool = AtomicBool::new(false);
static SOF_LAST_US: AtomicU32 = AtomicU32::new(0);
static SOF_FRAME: AtomicU16 = AtomicU16::new(0);
static SOF_TX_START_INSTR: AtomicU16 = AtomicU16::new(0);
static SOF_TX_PIN_MASK: AtomicU32 = AtomicU32::new(0);

// Pre-encoded words for the next SOF packet so the ISR starts PIO TX at once.
static NEXT_SOF_W0: AtomicU32 = AtomicU32::new(0);
static NEXT_SOF_W1: AtomicU32 = AtomicU32::new(0);
static NEXT_SOF_W2: AtomicU32 = AtomicU32::new(0);

#[inline(always)]
pub(crate) fn is_hw_sof_enabled() -> bool {
    HW_SOF_ENABLED.load(Ordering::Acquire)
}

#[inline(always)]
pub(crate) fn is_hw_sof_active() -> bool {
    HW_SOF_ENABLED.load(Ordering::Acquire) && SOF_ACTIVE.load(Ordering::Acquire)
}

#[inline(always)]
pub(crate) fn last_sof_us() -> u32 {
    SOF_LAST_US.load(Ordering::Acquire)
}

/// Enable hardware-timer Alarm 1 for full-speed SOF transmission.
///
/// Call this before starting the USB host controller. Bind `TIMER_IRQ_1`
/// (RP2040) or `TIMER0_IRQ_1` (RP235x) to [`on_sof_timer_interrupt`] and
/// unmask it on the core that owns the PIO USB bus.
pub fn enable_hw_sof_timer() {
    HW_SOF_ENABLED.store(true, Ordering::Release);
    // TIMER.inte is shared with embassy-rp's Alarm 0 time driver.
    critical_section::with(|_| {
        let timer = ram::timer();
        timer.intr().write(|w| w.set_alarm(1, true));
        timer.inte().modify(|w| w.set_alarm(1, true));
    });
}

fn preload_next_sof(frame: u16) {
    let words = crate::encoding::build_sof(frame);
    NEXT_SOF_W0.store(words[0], Ordering::Relaxed);
    NEXT_SOF_W1.store(words[1], Ordering::Relaxed);
    NEXT_SOF_W2.store(words[2], Ordering::Relaxed);
}

/// Start periodic 1.000 ms full-speed SOF transmission on Alarm 1.
pub(crate) fn start_fs_sof(tx_start_instr: u16, tx_pin_mask: u32) {
    if !is_hw_sof_enabled() {
        return;
    }
    critical_section::with(|_| {
        SOF_TX_START_INSTR.store(tx_start_instr, Ordering::Relaxed);
        SOF_TX_PIN_MASK.store(tx_pin_mask, Ordering::Relaxed);
        SOF_FRAME.store(0, Ordering::Relaxed);
        preload_next_sof(0);
        let now = ram::now_us();
        // Fire the first SOF in 50 us, then repeat on a 1.000 ms grid.
        let first_fire = now.wrapping_add(50);
        SOF_LAST_US.store(
            first_fire.wrapping_sub(FRAME_INTERVAL_US),
            Ordering::Release,
        );
        SOF_ACTIVE.store(true, Ordering::Release);
        let timer = ram::timer();
        timer.intr().write(|w| w.set_alarm(1, true));
        timer.alarm(1).write_value(first_fire);
    });
}

/// Stop Alarm 1 SOF transmission during bus reset or detach.
pub(crate) fn stop_fs_sof() {
    if !is_hw_sof_enabled() {
        return;
    }
    critical_section::with(|_| {
        SOF_ACTIVE.store(false, Ordering::Release);
        let timer = ram::timer();
        timer.armed().write(|w| w.set_armed(1 << 1));
        timer.intr().write(|w| w.set_alarm(1, true));
    });
}

/// Handle the Alarm 1 interrupt and emit one full-speed SOF packet.
///
/// Call this from `TIMER_IRQ_1` (RP2040) or `TIMER0_IRQ_1` (RP235x) on the
/// core that owns the PIO USB bus.
#[unsafe(link_section = ".data.ram_func")]
#[inline(never)]
pub fn on_sof_timer_interrupt<PIO: UsbPioInstance>() {
    let timer = ram::timer();
    timer.intr().write(|w| w.set_alarm(1, true));

    if !SOF_ACTIVE.load(Ordering::Acquire) {
        return;
    }

    let now = ram::now_us();
    let prev = SOF_LAST_US.load(Ordering::Relaxed);
    let dt = now.wrapping_sub(prev);

    // Stay locked to the 1.000 ms grid unless a full frame was missed.
    let new_grid = if (FRAME_INTERVAL_US.saturating_sub(100)..2 * FRAME_INTERVAL_US).contains(&dt) {
        prev.wrapping_add(FRAME_INTERVAL_US)
    } else {
        now
    };

    // Send the pre-encoded 3-word SOF packet directly on PIO SM0 (~3.5 us).
    let start_instr = SOF_TX_START_INSTR.load(Ordering::Relaxed);
    let pin_mask = SOF_TX_PIN_MASK.load(Ordering::Relaxed);
    let w0 = NEXT_SOF_W0.load(Ordering::Relaxed);
    let w1 = NEXT_SOF_W1.load(Ordering::Relaxed);
    let w2 = NEXT_SOF_W2.load(Ordering::Relaxed);

    ram::pio_sm_disable::<PIO, 0>();
    ram::pio_sm_clear_fifos::<PIO, 0>();
    ram::pio_sm_restart::<PIO, 0>();
    ram::pio_sm_exec_instr::<PIO, 0>(start_instr);
    ram::pio_sm_push_tx::<PIO, 0>(w0);
    ram::pio_sm_push_tx::<PIO, 0>(w1);
    ram::pio_sm_push_tx::<PIO, 0>(w2);
    PIO::REGS.irq().write(|w| w.set_irq(IRQ_TX_EOP_BIT));
    ram::pio_sm_enable::<PIO, 0>();

    // Wait for EOP and pin release before returning control of SM0.
    let tw = ram::now_us();
    while PIO::REGS.irq().read().irq() & IRQ_TX_EOP_BIT == 0 {
        if ram::now_us().wrapping_sub(tw) > TX_WAIT_TIMEOUT_US {
            break;
        }
    }
    let tw2 = ram::now_us();
    while PIO::REGS.dbg_padoe().read() & pin_mask != 0 {
        if ram::now_us().wrapping_sub(tw2) > TX_WAIT_TIMEOUT_US {
            break;
        }
    }

    // Publish the frame timestamp after EOP so waiting transfers start cleanly.
    SOF_LAST_US.store(new_grid, Ordering::Release);

    // Arm Alarm 1 for the next 1.000 ms mark. If the target is too close or
    // already past, schedule one full frame from now to avoid a 71-minute wrap.
    let mut next_alarm = new_grid.wrapping_add(FRAME_INTERVAL_US);
    if (next_alarm.wrapping_sub(ram::now_us()) as i32) <= 20 {
        next_alarm = ram::now_us().wrapping_add(FRAME_INTERVAL_US);
    }
    timer.alarm(1).write_value(next_alarm);

    // Advance the 11-bit frame counter and pre-encode the next SOF packet.
    let next_frame = SOF_FRAME.load(Ordering::Relaxed).wrapping_add(1) & 0x7ff;
    SOF_FRAME.store(next_frame, Ordering::Relaxed);
    preload_next_sof(next_frame);
}
