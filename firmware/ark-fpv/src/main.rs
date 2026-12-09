//! Stable Flight firmware for the ARK FPV (STM32H743) — stub.
//!
//! Runs the core `FlightLoop` at [`LOOP_RATE_HZ`] on the SysTick monotonic with placeholder
//! components (see [`stub`]): no sensors, no motors. RTIC schedules the tasks; `embassy-stm32`
//! drives the hardware, without the Embassy executor
//! ([board runtime](https://github.com/wboayue/stable-flight/blob/main/docs/architecture/flight-loop.md#board-runtime)).
//! Board setup (clocks, LEDs, memory map) comes from
//! [ark-fpv-discovery](https://github.com/wboayue/ark-fpv-discovery).
//!
//! | Task          | Trigger                  | Prio | Role                                        |
//! |---------------|--------------------------|------|---------------------------------------------|
//! | `flight_step` | every [`LOOP_PERIOD_MS`] | 2    | one `FlightLoop` tick                       |
//! | `heartbeat`   | every 1 s                | 1    | toggle green; blue = on rate, red = off     |
//!
//! Driver interrupts (DMA, embassy-time's TIM12) run at [`DRIVER_IRQ_PRIORITY`], above both
//! tasks: their handlers are short and only wake whoever awaits them.
//!
//! A panic disables interrupts and lights red alone. The IMU data-ready interrupt will pace
//! `flight_step` once the sensors land: TODO(#130).

#![no_std]
#![no_main]

mod stub;

use core::panic::PanicInfo;
use core::sync::atomic::{AtomicU32, Ordering};
use core::time::Duration;

use embassy_stm32::gpio::{Level, Output, Speed};
use embassy_stm32::interrupt::{InterruptExt, Priority};
use embassy_stm32::pac;

use rtic_monotonics::systick::prelude::*;

use stable_flight::estimation::Fused;
use stable_flight::estimation::fusion_nav::FusionNav;
use stable_flight::{
    ComposedVehicle, FlightLoop,
    guidance::copter::{CopterGuidance, CopterGuidanceConfig},
    mixers::TableMixer,
    stabilizers::copter::{CopterStabilizer, CopterStabilizerConfig},
};

use stub::{HeldSensors, HoldCommander, NullActuator};

systick_monotonic!(Mono, 1_000);

/// Core clock; SysTick runs from it.
const SYS_CLOCK_HZ: u32 = 400_000_000;
/// NVIC priority of embassy-stm32's interrupts: one level above `flight_step` (RTIC priority
/// `p` is NVIC level `16 - p` on the H743's 4 priority bits, so `flight_step` runs at P14).
/// Embassy's default is P0, the highest; keeping P0 to P12 free leaves room above the drivers
/// for hard timing such as DShot (#135).
const DRIVER_IRQ_PRIORITY: Priority = Priority::P13;
/// Flight loop rate. The 1 kHz monotonic schedules whole milliseconds, so it must divide 1000.
const LOOP_RATE_HZ: u32 = 250;
const LOOP_PERIOD_MS: u32 = 1_000 / LOOP_RATE_HZ;
const _: () = assert!(1_000 % LOOP_RATE_HZ == 0, "LOOP_RATE_HZ must divide 1000");
/// Ticks per heartbeat that still count as on-rate (one tick of phase slack either way).
const ON_RATE_TICKS: core::ops::RangeInclusive<u32> = LOOP_RATE_HZ - 1..=LOOP_RATE_HZ + 1;

/// Flight loop ticks since boot; `heartbeat` checks the rate from its per-second delta.
static TICKS: AtomicU32 = AtomicU32::new(0);
/// Ticks that finished after their next slot was due; any in a heartbeat window shows red.
static OVERRUNS: AtomicU32 = AtomicU32::new(0);

type Flight = FlightLoop<
    HoldCommander,
    ComposedVehicle<Fused<HeldSensors, FusionNav>, NullActuator>,
    CopterGuidance,
    CopterStabilizer,
    TableMixer<4>,
    (),
>;

#[rtic::app(device = embassy_stm32::pac, peripherals = false, dispatchers = [FDCAN1_IT0, FDCAN2_IT0])]
mod app {
    use super::*;

    // Status LED indices into `Local::leds` — ARK FPV pins PE3/PE4/PE5, active-low.
    const LED_RED: usize = 0;
    const LED_GREEN: usize = 1;
    const LED_BLUE: usize = 2;

    #[shared]
    struct Shared {}

    #[local]
    struct Local {
        flight: Flight,
        leds: [Output<'static>; 3],
    }

    #[init]
    fn init(cx: init::Context) -> (Shared, Local) {
        let mut core = cx.core;
        // Code runs from flash with wait states; the I-cache hides them. The D-cache stays
        // off until DMA buffers get a coherency plan.
        core.SCB.enable_icache();
        Mono::start(core.SYST, SYS_CLOCK_HZ);

        let p = embassy_stm32::init(embassy_config());
        // embassy-time's timer enables its interrupt at P0 and takes no priority setting.
        // RTIC's `init` runs with interrupts off, so nothing fires before this.
        pac::Interrupt::TIM8_BRK_TIM12.set_priority(DRIVER_IRQ_PRIORITY);

        // Active-low (LOW = lit): start all three HIGH (off). Red must stay on PE3: the panic
        // handler drives it directly.
        let leds = [
            Output::new(p.PE3, Level::High, Speed::Low),
            Output::new(p.PE4, Level::High, Speed::Low),
            Output::new(p.PE5, Level::High, Speed::Low),
        ];

        let mut flight = FlightLoop::new(
            HoldCommander,
            ComposedVehicle::new(Fused::new(HeldSensors, FusionNav::default()), NullActuator),
            CopterGuidance::new(CopterGuidanceConfig::default()),
            CopterStabilizer::new(CopterStabilizerConfig::default()),
            TableMixer::quad_x(),
            (),
        );
        flight.prime();

        flight_step::spawn().ok();
        heartbeat::spawn().ok();

        (Shared {}, Local { flight, leds })
    }

    /// Steps the flight loop on an absolute schedule (`delay_until`), so work time doesn't
    /// stretch the period. A tick that runs into the next slot counts an overrun and drops the
    /// missed slots rather than running catch-up steps back to back, so the task always
    /// yields and a slow loop shows up as a low tick count. Each step records the measured time
    /// since the previous one started, so telemetry streams keep their rates through an overrun.
    #[task(priority = 2, local = [flight])]
    async fn flight_step(cx: flight_step::Context) {
        let period = rtic_monotonics::fugit::ExtU32::millis(LOOP_PERIOD_MS);
        let dt = Duration::from_millis(u64::from(LOOP_PERIOD_MS));
        let mut next = Mono::now();
        // When the previous step started; the first step records the nominal period.
        let mut last_step = None;

        loop {
            let step_start = Mono::now();
            let elapsed = match last_step.replace(step_start) {
                Some(last) => Duration::from_millis(u64::from((step_start - last).as_millis())),
                None => dt,
            };
            cx.local.flight.step_timed(dt, elapsed);
            TICKS.fetch_add(1, Ordering::Relaxed);

            next += period;
            let now = Mono::now();
            if now >= next {
                OVERRUNS.fetch_add(1, Ordering::Relaxed);
                next = now + period;
            }
            Mono::delay_until(next).await;
        }
    }

    /// Toggles green every second, and lights blue if the flight loop ran [`LOOP_RATE_HZ`]
    /// times without an overrun in the last second, red if not.
    #[task(priority = 1, local = [leds])]
    async fn heartbeat(cx: heartbeat::Context) {
        let leds = cx.local.leds;
        let mut last_ticks = TICKS.load(Ordering::Relaxed);
        let mut last_overruns = OVERRUNS.load(Ordering::Relaxed);
        let mut green_on = false;
        let mut next = Mono::now();

        loop {
            next += rtic_monotonics::fugit::ExtU32::millis(1_000);
            Mono::delay_until(next).await;

            let ticks = TICKS.load(Ordering::Relaxed);
            let overruns = OVERRUNS.load(Ordering::Relaxed);
            let on_rate = ON_RATE_TICKS.contains(&ticks.wrapping_sub(last_ticks))
                && overruns == last_overruns;
            last_ticks = ticks;
            last_overruns = overruns;

            green_on = !green_on;
            // Level::Low lights an LED.
            leds[LED_GREEN].set_level(Level::from(!green_on));
            leds[LED_BLUE].set_level(Level::from(!on_rate));
            leds[LED_RED].set_level(Level::from(on_rate));
        }
    }
}

/// Clocks and driver interrupt priorities for `embassy_stm32::init`.
///
/// - SYSCLK: HSI 64 MHz / 4 = 16 MHz × 50 = 800 MHz VCO, P / 2 = 400 MHz ([`SYS_CLOCK_HZ`]),
///   on VOS1; AHB and APB1-4 at / 2 = 200 MHz and 100 MHz, the H743's limits.
/// - PLL1_Q: VCO / 8 = 100 MHz, SPI1's kernel clock (embassy's default SPI1-3 mux) for the IMU
///   (#130).
/// - HSI48 trimmed from USB start-of-frame (CRS), the USB kernel clock (#155).
fn embassy_config() -> embassy_stm32::Config {
    use embassy_stm32::rcc::{
        AHBPrescaler, APBPrescaler, HSIPrescaler, Hsi48Config, Pll, PllDiv, PllMul, PllPreDiv,
        PllSource, Sysclk, VoltageScale, mux,
    };

    let mut config = embassy_stm32::Config::default();
    let rcc = &mut config.rcc;
    rcc.hsi = Some(HSIPrescaler::DIV1);
    // CSI clocks the I/O compensation cell, which embassy enables only with CSI on.
    rcc.csi = true;
    rcc.hsi48 = Some(Hsi48Config {
        sync_from_usb: true,
    });
    rcc.pll1 = Some(Pll {
        source: PllSource::HSI,
        prediv: PllPreDiv::DIV4,
        mul: PllMul::MUL50,
        divp: Some(PllDiv::DIV2),
        divq: Some(PllDiv::DIV8),
        divr: None,
        fracn: None,
    });
    rcc.sys = Sysclk::PLL1_P;
    rcc.ahb_pre = AHBPrescaler::DIV2;
    rcc.apb1_pre = APBPrescaler::DIV2;
    rcc.apb2_pre = APBPrescaler::DIV2;
    rcc.apb3_pre = APBPrescaler::DIV2;
    rcc.apb4_pre = APBPrescaler::DIV2;
    rcc.voltage_scale = VoltageScale::Scale1;
    rcc.mux.spi123sel = mux::Saisel::PLL1_Q;
    rcc.mux.usbsel = mux::Usbsel::HSI48;

    config.bdma_interrupt_priority = DRIVER_IRQ_PRIORITY;
    config.dma_interrupt_priority = DRIVER_IRQ_PRIORITY;
    config.mdma_interrupt_priority = DRIVER_IRQ_PRIORITY;
    config
}

/// Stops everything and lights red alone (PE3 low, green/blue high), so a panic can't leave a
/// stale blue. Before `init` configures the LEDs these writes have no visible effect.
#[panic_handler]
fn panic(_info: &PanicInfo) -> ! {
    cortex_m::interrupt::disable();
    // SAFETY: interrupts are off and this never returns, so nothing else touches GPIOE; BSRR
    // writes are atomic set/reset of the named pins only.
    pac::GPIOE.bsrr().write(|w| {
        w.set_br(3, true);
        w.set_bs(4, true);
        w.set_bs(5, true);
    });
    loop {
        cortex_m::asm::wfi();
    }
}
