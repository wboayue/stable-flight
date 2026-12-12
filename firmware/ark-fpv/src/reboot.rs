//! Restarting the board on the link's request: a reset, or a reset into the STM32's ROM USB DFU
//! bootloader (`0483:df11`) to flash new firmware with no hands on BOOT0.
//!
//! A restart into DFU leaves a mark in RAM that survives the reset, then resets. The next boot
//! sees the mark first thing in `init`, before any clock or peripheral setup, so the chip is as
//! it comes out of reset, the state the ROM bootloader expects. It clears the mark, arms the
//! independent watchdog, and jumps to the bootloader.
//!
//! The watchdog brings the board back. The ROM's DFU leave (`dfu-util :leave`) never runs the
//! firmware on this board, and the ROM doesn't feed the watchdog while DFU idles, but each
//! dfu-util download call restarts its countdown (bench, `docs/findings/ark-fpv-dfu.md`). So
//! `just fw-flash` writes one 128 KB sector per call, ends with the leave, and the watchdog
//! resets the chip into the new firmware about 35 s after the last call began. A DFU request
//! nobody flashes after boots the old firmware again the same way.

use core::mem::MaybeUninit;
use core::ptr::{addr_of, addr_of_mut, read_volatile, write_volatile};

use cortex_m::peripheral::{NVIC, SCB, SYST};
use embassy_stm32::pac;
use embassy_stm32::pac::iwdg::vals::{Key, Pr};

/// Where the H743's ROM bootloader's vector table starts (AN2606, STM32H74xxx/75xxx system
/// memory): its initial stack pointer, then its reset handler.
const ROM_BOOTLOADER: u32 = 0x1FF0_9800;

/// The mark: a word and its complement, so RAM's random contents at power-on can't pass for it.
const DFU_MARK: u64 = 0xDF00_B007_20FF_4FF8;

/// The watchdog's longest timeout: the 32 kHz LSI / 256 counting down from 4095, about 33 s
/// (35–36 s measured on the bench board). Each sector write must fit in it: 23–24 s for a full
/// 128 KB sector.
const WATCHDOG_PRESCALER: Pr = Pr::DIVIDE_BY256;
const WATCHDOG_RELOAD: u16 = 0x0FFF;

/// Set by [`restart`] for the next boot: in `.uninit`, which startup neither zeroes nor
/// copies, so a reset keeps it. Read and written only through volatile pointers, as one aligned
/// 64-bit word: AXI SRAM's ECC holds a narrower write in a buffer until its 64-bit word is
/// complete, and a reset drops the buffer (a 4-byte-aligned `[u32; 2]` mark was lost, bench).
#[unsafe(link_section = ".uninit.DFU_MARK")]
static mut MARK: MaybeUninit<u64> = MaybeUninit::uninit();

/// Resets the chip now; into the ROM DFU bootloader at the next boot when `to_bootloader`.
pub fn restart(to_bootloader: bool) -> ! {
    if to_bootloader {
        write_mark(DFU_MARK);
    }
    SCB::sys_reset()
}

/// Enters the ROM DFU bootloader if the last boot asked to, and returns otherwise. Call first
/// in `init`, before clocks or peripherals are set up: the bootloader expects the chip as reset
/// leaves it, and RTIC's `init` runs with interrupts masked, so none fires on the way.
pub fn enter_bootloader_if_requested(syst: &mut SYST, nvic: &mut NVIC, scb: &mut SCB) {
    if read_mark() != DFU_MARK {
        return;
    }
    // Cleared first: the next reset, the watchdog's after flashing, must boot the firmware.
    write_mark(0);
    arm_watchdog();

    syst.disable_interrupt();
    syst.disable_counter();
    // RTIC's `main` enabled its dispatchers' interrupts; the bootloader sets up its own.
    for (enable, pending) in nvic.icer.iter().zip(nvic.icpr.iter()) {
        // SAFETY: writing all ones to ICER and ICPR disables and unpends every interrupt; the
        // firmware's handlers never run again before the jump.
        unsafe {
            enable.write(u32::MAX);
            pending.write(u32::MAX);
        }
    }
    // SAFETY: the ROM's vector table is valid for the life of the chip; the bootloader
    // starts with interrupts unmasked and its own vector table, as from a reset.
    unsafe {
        scb.vtor.write(ROM_BOOTLOADER);
        cortex_m::interrupt::enable();
        let rom = ROM_BOOTLOADER as *const u32;
        cortex_m::asm::bootstrap(
            read_volatile(rom) as *const u32,
            read_volatile(rom.add(1)) as *const u32,
        )
    }
}

/// Starts the independent watchdog at its longest timeout. Nothing can stop it short of a
/// reset, which also stops it, so a normal boot afterwards runs without it.
fn arm_watchdog() {
    let iwdg = pac::IWDG1;
    iwdg.kr().write(|w| w.set_key(Key::START));
    iwdg.kr().write(|w| w.set_key(Key::ENABLE));
    iwdg.pr().write(|w| w.set_pr(WATCHDOG_PRESCALER));
    iwdg.rlr().write(|w| w.set_rl(WATCHDOG_RELOAD));
    // The new prescaler and reload cross into the LSI's clock domain before they count.
    while iwdg.sr().read().pvu() || iwdg.sr().read().rvu() {}
    iwdg.kr().write(|w| w.set_key(Key::RESET));
}

fn read_mark() -> u64 {
    // SAFETY: `MARK` is a plain `u64` of any bit pattern; only `init` and the reboot task
    // touch it, one before the other starts.
    unsafe { read_volatile(addr_of!(MARK).cast::<u64>()) }
}

fn write_mark(mark: u64) {
    // SAFETY: as in `read_mark`.
    unsafe { write_volatile(addr_of_mut!(MARK).cast::<u64>(), mark) }
}
