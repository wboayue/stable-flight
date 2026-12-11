//! Stable Flight firmware for the ARK FPV (STM32H743) — stub.
//!
//! Runs the core `FlightLoop` at [`LOOP_RATE_HZ`] on the SysTick monotonic with placeholder
//! sensors and motors (see [`stub`]): nothing is read or driven. With `link-native` (the
//! default) a companion flies it over the USB port ([`usb`]): a `FailsafeCommander` flies the
//! link's commands while they're fresh and holds otherwise, telemetry goes out over the link,
//! and params are served between ticks. Without it, the stub `HoldCommander` flies alone with no
//! telemetry. RTIC schedules the tasks; `embassy-stm32`
//! drives the hardware, without the Embassy executor
//! ([board runtime](https://github.com/wboayue/stable-flight/blob/main/docs/architecture/flight-loop.md#board-runtime)).
//! Board setup (clocks, LEDs) comes from
//! [ark-fpv-discovery](https://github.com/wboayue/ark-fpv-discovery); the memory map
//! (`memory.x`) is in the [spec sheet](https://github.com/wboayue/stable-flight/blob/main/docs/hardware/ark-fpv.md).
//!
//! | Task          | Trigger                  | Prio | Role                                        |
//! |---------------|--------------------------|------|---------------------------------------------|
//! | `flight_step` | every [`LOOP_PERIOD_MS`] | 2    | one `FlightLoop` tick                       |
//! | `heartbeat`   | every 1 s                | 1    | toggle green; blue = on rate, red = off     |
//! | `usb_link`    | USB interrupt, 1 ms      | 1    | the link's frames over USB (`link-native`)  |
//!
//! Driver interrupts (DMA, embassy-time's TIM12, OTG_FS) run at [`DRIVER_IRQ_PRIORITY`], above
//! the tasks: their handlers are short and only wake whoever awaits them.
//!
//! A panic disables interrupts and lights red alone. The IMU data-ready interrupt will pace
//! `flight_step` once the sensors land: TODO(#130).

#![no_std]
#![no_main]

mod stub;
#[cfg(feature = "link-native")]
mod usb;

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

#[cfg(feature = "link-native")]
use stable_flight::commanders::{FailsafeCommander, FailsafeConfig, HoldCommander};
#[cfg(feature = "link-native")]
use stable_flight_link::commander::LinkCommander;
#[cfg(feature = "link-native")]
use stable_flight_link::fc::{FcLink, FcLinkConfig, FcPoller};
#[cfg(feature = "link-native")]
use stable_flight_link::publisher::{LinkPublisher, LinkPublisherConfig};
#[cfg(feature = "link-native")]
use stable_flight_link::stream::{QueueRx, QueueTx};
#[cfg(feature = "link-native")]
use usb::UsbLink;

use stub::{HeldSensors, NullActuator};

#[cfg(all(feature = "bench-armed", feature = "link-native"))]
compile_error!(
    "bench-armed arms the stub commander, which link-native replaces; build without the link \
     (`just fw-build bench-armed`), or arm from the ground station"
);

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

/// The companion's commands while fresh, a position hold while not (and from boot until the
/// first frame arrives).
#[cfg(feature = "link-native")]
type Commander = FailsafeCommander<LinkCommander<'static>, HoldCommander>;
#[cfg(not(feature = "link-native"))]
type Commander = stub::HoldCommander;

#[cfg(feature = "link-native")]
type Telemetry = LinkPublisher<'static, QueueTx<'static>>;
#[cfg(not(feature = "link-native"))]
type Telemetry = ();

/// Reads the link between ticks; nothing without it.
#[cfg(feature = "link-native")]
type Poller = FcPoller<'static, QueueRx<'static>>;
#[cfg(not(feature = "link-native"))]
type Poller = ();

type Flight = FlightLoop<
    Commander,
    ComposedVehicle<Fused<HeldSensors, FusionNav>, NullActuator>,
    CopterGuidance,
    CopterStabilizer,
    TableMixer<4>,
    Telemetry,
>;

/// Param requests and replies the link queues (holding one fewer), as the SITL examples size
/// them.
#[cfg(feature = "link-native")]
type BoardLink = FcLink<32, 16>;

/// What the link borrows for as long as the board runs: an RTIC `init` local, so `'static`.
/// Empty without `link-native`.
#[cfg(feature = "link-native")]
struct LinkStorage {
    fc_link: BoardLink,
    queues: usb::LinkQueues,
}
#[cfg(not(feature = "link-native"))]
struct LinkStorage;

impl LinkStorage {
    const fn new() -> Self {
        #[cfg(feature = "link-native")]
        return Self {
            fc_link: FcLink::new(),
            queues: usb::LinkQueues::new(),
        };
        #[cfg(not(feature = "link-native"))]
        return Self;
    }
}

/// Without `link-native` there is no USB link. RTIC builds every task whatever its `cfg`, so the
/// USB task needs this to compile; it's never spawned.
#[cfg(not(feature = "link-native"))]
struct UsbLink;

#[cfg(not(feature = "link-native"))]
impl UsbLink {
    async fn serve(&mut self) {}
}

/// How often a `Downlink::Record` goes out: 10 Hz, the target for #155.
#[cfg(feature = "link-native")]
const RECORD_INTERVAL: Duration = Duration::from_millis(100);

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
        poller: Poller,
        usb_link: UsbLink,
        leds: [Output<'static>; 3],
    }

    #[init(local = [link_storage: LinkStorage = LinkStorage::new()])]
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

        #[cfg(feature = "link-native")]
        let (commander, telemetry, poller, usb_link) = {
            let LinkStorage { fc_link, queues } = cx.local.link_storage;
            pac::Interrupt::OTG_FS.set_priority(DRIVER_IRQ_PRIORITY);
            let (rx, tx, stream_in, stream_out) = queues.split();
            let config = FcLinkConfig {
                publisher: LinkPublisherConfig {
                    record_interval: Some(RECORD_INTERVAL),
                    ..LinkPublisherConfig::default()
                },
                ..FcLinkConfig::default()
            };
            let (poller, publisher, link_commander) = fc_link.wire_linked(rx, tx, config);
            let commander = FailsafeCommander::new(
                link_commander,
                HoldCommander::default(),
                FailsafeConfig::default(),
            )
            .unwrap_or_else(|_| unreachable!("the default failsafe config is valid"));

            let pins = usb::UsbPins {
                otg: p.USB_OTG_FS,
                dp: p.PA12,
                dm: p.PA11,
            };
            let usb_link = UsbLink {
                pins,
                input: stream_in,
                output: stream_out,
            };
            usb_link::spawn().ok();
            (commander, publisher, poller, usb_link)
        };
        #[cfg(not(feature = "link-native"))]
        let (commander, telemetry, poller, usb_link) = {
            let LinkStorage = cx.local.link_storage;
            (stub::HoldCommander, (), (), UsbLink)
        };

        let mut flight = FlightLoop::new(
            commander,
            ComposedVehicle::new(Fused::new(HeldSensors, FusionNav::default()), NullActuator),
            CopterGuidance::new(CopterGuidanceConfig::default()),
            CopterStabilizer::new(CopterStabilizerConfig::default()),
            TableMixer::quad_x(),
            telemetry,
        );
        flight.prime();

        flight_step::spawn().ok();
        heartbeat::spawn().ok();

        (
            Shared {},
            Local {
                flight,
                poller,
                usb_link,
                leds,
            },
        )
    }

    /// Steps the flight loop on an absolute schedule (`delay_until`), so work time doesn't
    /// stretch the period. A tick that runs into the next slot counts an overrun and drops the
    /// missed slots rather than running catch-up steps back to back, so the task always
    /// yields and a slow loop shows up as a low tick count. Each step records the measured time
    /// since the previous one started, so telemetry streams keep their rates through an overrun.
    /// Before each step the link is read (`link-native`): its commands reach this tick, and
    /// param writes apply between ticks.
    #[task(priority = 2, local = [flight, poller])]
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
            poll_link(cx.local.poller, cx.local.flight);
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

    /// The link's frames over USB, for as long as the board runs (`link-native`).
    #[task(priority = 1, local = [usb_link])]
    async fn usb_link(cx: usb_link::Context) {
        cx.local.usb_link.serve().await
    }
}

/// Routes the link's waiting frames (commands to the commander's queue) and serves params from
/// `flight`. A receive error can't happen: the router's buffer holds any frame.
#[cfg(feature = "link-native")]
fn poll_link(poller: &mut Poller, flight: &mut Flight) {
    let _ = poller.poll(flight);
}

#[cfg(not(feature = "link-native"))]
fn poll_link(_poller: &mut Poller, _flight: &mut Flight) {}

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
