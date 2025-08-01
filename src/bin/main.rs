#![no_std]
#![no_main]
#![deny(
    clippy::mem_forget,
    reason = "mem::forget is generally not safe to do with esp_hal types, especially those \
    holding buffers for the duration of a data transfer."
)]

use defmt::info;
use drone_os::motor::Motor;
use drone_os::ruddervators::Ruddervators;
use embassy_executor::Spawner;
use embassy_time::{Duration, Timer};
use esp_hal::i2c::master::Config;
use esp_hal::timer::systimer::SystemTimer;
use esp_hal::{clock::CpuClock, i2c::master::I2c};
use panic_rtt_target as _;

extern crate alloc;

// This creates a default app-descriptor required by the esp-idf bootloader.
// For more information see: <https://docs.espressif.com/projects/esp-idf/en/stable/esp32/api-reference/system/app_image_format.html#application-description>
esp_bootloader_esp_idf::esp_app_desc!();

#[esp_hal_embassy::main]
async fn main(_spawner: Spawner) {
    rtt_target::rtt_init_defmt!();

    let config = esp_hal::Config::default().with_cpu_clock(CpuClock::max());
    let peripherals = esp_hal::init(config);

    esp_alloc::heap_allocator!(size: 64 * 1024);
    // COEX needs more RAM - so we've added some more
    esp_alloc::heap_allocator!(#[unsafe(link_section = ".dram2_uninit")] size: 64 * 1024);

    let timer0 = SystemTimer::new(peripherals.SYSTIMER);
    esp_hal_embassy::init(timer0.alarm0);

    info!("Embassy initialized!");

    let i2c = I2c::new(peripherals.I2C0, Config::default())
        .unwrap()
        .with_scl(peripherals.GPIO1)
        .with_sda(peripherals.GPIO2)
        .into_async();

    let mut ruddervators = Ruddervators::new(i2c).await.unwrap();

    Timer::after(Duration::from_millis(500)).await;

    ruddervators.set_pitch_yaw(0, 0).await.unwrap();
    Timer::after(Duration::from_secs(1)).await;

    ruddervators.set_pitch_yaw(-90, 0).await.unwrap();
    Timer::after(Duration::from_millis(250)).await;

    ruddervators.set_pitch_yaw(90, 0).await.unwrap();
    Timer::after(Duration::from_millis(250)).await;

    ruddervators.set_pitch_yaw(0, 0).await.unwrap();
    Timer::after(Duration::from_secs(1)).await;

    ruddervators.set_pitch_yaw(0, -90).await.unwrap();
    Timer::after(Duration::from_millis(250)).await;

    ruddervators.set_pitch_yaw(0, 90).await.unwrap();
    Timer::after(Duration::from_millis(250)).await;

    ruddervators.set_pitch_yaw(0, 0).await.unwrap();
    Timer::after(Duration::from_secs(1)).await;

    let mut motor = Motor::new(ruddervators.destroy()).await.unwrap();

    info!("Calibrate");
    motor.calibrate_esc().await.unwrap();

    for i in 0..=10 {
        motor.set_throttle(i * 10).await.unwrap();
        Timer::after(Duration::from_secs(2)).await;
    }

    for i in (0..=10).rev() {
        motor.set_throttle(i * 10).await.unwrap();
        Timer::after(Duration::from_secs(2)).await;
    }

    loop {
        Timer::after(Duration::from_secs(5)).await;
    }
}
