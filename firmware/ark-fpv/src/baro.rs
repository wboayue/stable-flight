//! The BMP388/390 barometer on I2C2 (SCL PF1, SDA PF0, address 0x76), read by an async task
//! over DMA1 ([spec sheet](https://github.com/wboayue/stable-flight/blob/main/docs/hardware/bmp3xx.md)).

use cortex_m::peripheral::DWT;
use embassy_stm32::i2c::{self, I2c};
use embassy_stm32::peripherals::{DMA1_CH0, DMA1_CH1, I2C2, PF0, PF1};
use embassy_stm32::time::Hertz;
use embassy_stm32::{Peri, bind_interrupts, dma};
use heapless::spsc::Producer;
use rtic_monotonics::fugit::ExtU32;
use rtic_monotonics::systick::prelude::*;
use stable_flight::estimation::BaroSample;
use stable_flight_drivers::PressureAltitude;
use stable_flight_drivers::bmp3xx::{self, Bmp3xx, Config, Odr, Oversampling};

use crate::Mono;
use crate::sensors::{BARO_QUEUE, RawReading, TaskStats};

bind_interrupts!(struct Irqs {
    I2C2_EV => i2c::EventInterruptHandler<I2C2>;
    I2C2_ER => i2c::ErrorInterruptHandler<I2C2>;
    DMA1_STREAM0 => dma::InterruptHandler<DMA1_CH0>;
    DMA1_STREAM1 => dma::InterruptHandler<DMA1_CH1>;
});

/// The board ties SDO low (board map, #131).
const ADDRESS: u8 = bmp3xx::ADDRESS_SDO_LOW;
/// 50 Hz with pressure ×8 and temperature ×1: the datasheet's drone settings, the driver's
/// default.
const CONFIG: Config = Config {
    odr: Odr::Hz50,
    pressure_oversampling: Oversampling::X8,
    temperature_oversampling: Oversampling::X1,
};
/// Readings a second, for the diagnostics.
#[cfg(feature = "link-native")]
pub const RATE_HZ: u32 = 1_000_000 / CONFIG.odr.period_us();
/// Fast mode, the chip's top rate.
const I2C_FREQUENCY: Hertz = Hertz::khz(400);
/// Readings skipped before the altitude datum: the chip's first second after start-up reads
/// about 25 Pa (2 m) high on this board (spec sheet, `docs/hardware/bmp3xx.md`).
const SETTLE_READINGS: u16 = 50;
/// Readings averaged into the altitude datum: the second second's.
const DATUM_READINGS: u16 = 50;
/// Wait before trying again to start a chip that didn't answer, in ms.
const RETRY_MS: u32 = 1_000;

/// Reads, errors, and timing, for the diagnostics.
pub static STATS: TaskStats = TaskStats::new();
/// The newest height above the boot datum in m (up positive), before the estimator, for
/// `fc_diag raw`.
pub static RAW_ALTITUDE: RawReading<f32> = RawReading::new();

/// The bus buffer the driver reads through: DMA1 reaches it in AXI SRAM, not on the stack in
/// DTCM.
pub type BusBuffer = [u8; bmp3xx::BUS_BUFFER_BYTES];

/// The barometer's peripheral, pins, and DMA channels.
pub struct BaroPins {
    pub i2c: Peri<'static, I2C2>,
    pub scl: Peri<'static, PF1>,
    pub sda: Peri<'static, PF0>,
    pub tx_dma: Peri<'static, DMA1_CH0>,
    pub rx_dma: Peri<'static, DMA1_CH1>,
}

/// The barometer task's state.
pub struct Baro {
    pub pins: BaroPins,
    pub buffer: &'static mut BusBuffer,
    /// Where altitudes go, for [`BoardSensors`](crate::sensors::BoardSensors).
    pub samples: Producer<'static, BaroSample, BARO_QUEUE>,
}

impl Baro {
    /// Starts the barometer, retrying every [`RETRY_MS`] until it answers, then reads it at
    /// its rate for as long as the board runs. After [`SETTLE_READINGS`], the next
    /// [`DATUM_READINGS`] set the altitude datum; each after that queues an altitude above it. A failed read is counted and
    /// skipped. I2C2's interrupts run at whatever NVIC priority they were given before this.
    pub async fn run(&mut self) -> ! {
        let mut config = i2c::Config::default();
        config.frequency = I2C_FREQUENCY;
        let pins = &mut self.pins;
        let bus = I2c::new(
            pins.i2c.reborrow(),
            pins.scl.reborrow(),
            pins.sda.reborrow(),
            pins.tx_dma.reborrow(),
            pins.rx_dma.reborrow(),
            Irqs,
            config,
        );
        let mut baro = Bmp3xx::new(bus, ADDRESS, self.buffer);
        while baro.init(CONFIG, &mut embassy_time::Delay).await.is_err() {
            STATS.start_failed();
            Mono::delay(RETRY_MS.millis()).await;
        }

        let mut altitude = PressureAltitude::new(SETTLE_READINGS, DATUM_READINGS);
        let period = (CONFIG.odr.period_us() / 1_000).millis();
        let mut next = Mono::now();
        loop {
            next += period;
            Mono::delay_until(next).await;
            let start = DWT::cycle_count();
            let reading = baro.read().await;
            STATS.read(start, reading.is_ok());
            let Ok(reading) = reading else {
                continue;
            };
            if let Some(altitude_m) = altitude.update(reading.pressure_pa) {
                RAW_ALTITUDE.set(altitude_m);
                // A full queue means ticks aren't running: this reading is dropped, and the
                // first tick after takes the newest one queued, as old as the stall.
                let _ = self.samples.enqueue(BaroSample { altitude_m });
            }
        }
    }
}
