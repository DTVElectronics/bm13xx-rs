//! One BM1370 on an ESP32-S3: find the chip, bring it up, mine a made-up job, print the nonces.
//!
//! This has been compiled, not run. Check the pins and the board description against your hardware,
//! and have the core voltage on before the chip is released from reset: this driver does not know
//! about power supplies.

#![no_std]
#![no_main]

use bm13xx::protocol::Header;
use bm13xx::*;
use bm13xx_io::io::ErrorKind;
use bm13xx_io::{Chain, EmbassyClock, Halves};
use embassy_executor::Spawner;
use embassy_time::{Duration, Ticker};
use esp_backtrace as _;
use esp_hal::gpio::{Level, Output, OutputConfig};
use esp_hal::timer::timg::TimerGroup;
use esp_hal::uart::{Config as UartConfig, Uart};
use esp_println::println;
use static_cell::StaticCell;

esp_bootloader_esp_idf::esp_app_desc!();

const BOARD: Board = Board {
    chips: 1,
    domains: 1,
    baud: 1_000_000,
    io_drive: IoDrive {
        normal: 0x0001_1111,
        domain_end: None,
    },
    relay: RelayRule::None,
    ..boards::S21_XP
};

#[esp_rtos::main]
async fn main(_spawner: Spawner) {
    let peripherals = esp_hal::init(esp_hal::Config::default());
    let timers = TimerGroup::new(peripherals.TIMG0);
    esp_rtos::start(timers.timer0, peripherals.FROM_CPU_INTR0);

    let config = UartConfig::default();
    let uart = Uart::new(peripherals.UART1, config).expect("a valid configuration");
    let uart = uart.with_tx(peripherals.GPIO17).with_rx(peripherals.GPIO18);
    let (rx, tx) = uart.into_async().split();
    let port = Halves::new(rx, tx, |rx, tx, baud| {
        let config = config.with_baudrate(baud);
        rx.apply_config(&config)
            .and_then(|()| tx.apply_config(&config))
            .map_err(|_| ErrorKind::InvalidInput)
    });
    let reset = Output::new(peripherals.GPIO1, Level::Low, OutputConfig::default());

    static ENGINE: StaticCell<Engine<1>> = StaticCell::new();
    let engine = ENGINE.init(
        Engine::new(Config {
            chip: &chips::BM1370,
            board: BOARD,
            operating: Operating {
                start: Hertz::khz(62_500),
                target: Hertz::mhz(400),
                version_mask: 0x1fff_e000,
                ticket_difficulty: 256,
            },
            accept_experimental: true,
        })
        .expect("the board fits the chip"),
    );
    let mut chain = Chain::new(engine, port, reset, EmbassyClock);
    chain.engine_mut().bring_up().expect("it is down");

    let mut new_job = Ticker::every(Duration::from_secs(10));
    let mut jobs = 0u32;
    loop {
        use embassy_futures::select::{Either, select};
        // `next_event` is dropped when the ticker is first. That is fine.
        match select(chain.next_event(), new_job.next()).await {
            Either::First(Ok(Event::Nonce(nonce))) => println!("{:?}", nonce),
            Either::First(Ok(Event::WorkWanted)) | Either::Second(()) => {
                jobs += 1;
                let mut merkle_root = [0x5a; 32];
                merkle_root[..4].copy_from_slice(&jobs.to_le_bytes());
                let header = Header {
                    version: 0x2000_0000,
                    prev_hash: [0xa5; 32],
                    merkle_root,
                    time: 1_700_000_000,
                    bits: 0x1702_4ce1,
                };
                if let Err(error) = chain.engine_mut().send_job(&Job::from(header)) {
                    println!("no job sent: {:?}", error);
                }
            }
            Either::First(Ok(event)) => println!("{:?}", event),
            Either::First(Err(fault)) => println!("{}", fault),
        }
    }
}
