//! ELRS radio inputs switcher. It acts like a proxy switching between multiple radio inputs.
//!
//! This assumes that input 1 is connected to A10 pin, input 2 to A3 pin and output to B10 pin.
//! By default it listens to AUX4 value and when it changes corresponding input becomes active.

#![deny(unsafe_code)]
#![no_std]
#![no_main]

use core::sync::atomic::{AtomicI8, AtomicU8, Ordering};
use crsf::{OwnedRawPacket, Packet, PacketReader as CrsfPacketReader, PacketPayload};
use defmt::*;
use defmt_rtt as _;
use embassy_executor::Spawner;
use embassy_rp::peripherals::{PIO0, PIO1, UART0, UART1};
use embassy_rp::pio::{self, Pio};
use embassy_rp::pio_programs::uart::{PioUartTx, PioUartTxProgram};
use embassy_rp::pio_programs::ws2812::{PioWs2812, PioWs2812Program};
use embassy_rp::uart::{self, UartRx};
// use embassy_stm32::bind_interrupts;
// use embassy_stm32::exti::{Channel as ExtiChannel, ExtiInput};
// use embassy_stm32::gpio::{AnyPin, Input, Level, Output, Pin, Pull, Speed};
// use embassy_stm32::peripherals::{USART1, USART2, USART3, DMA1_CH2, DMA1_CH4};
// use embassy_stm32::usart::{Config as UartConfig, InterruptHandler, UartRx, UartTx};
use embassy_sync::blocking_mutex::raw::ThreadModeRawMutex;
use embassy_sync::channel::Channel;
use embassy_sync::watch::Watch;
use embassy_time::Timer;
use embedded_io_async::Write;
use panic_probe as _;

#[path = "../common.rs"]
mod common;
use common::*;
use smart_leds::{brightness, colors, gamma};

const CRSF_BAUDRATE: u32 = 420_000;

static SWITCH_MODE: AtomicU8 = AtomicU8::new(SwitchMode::Independent as u8);

static ACTIVE_RX: AtomicI8 = AtomicI8::new(-1);

static PACKETS_QUEUE: Watch<ThreadModeRawMutex, OwnedRawPacket, 1> = Watch::new();

#[repr(u8)]
#[derive(Clone, Copy, Format)]
enum SwitchMode {
    Independent = 0,
    // We construct it from u8 value
    #[allow(dead_code)]
    Simultaneous,
    // TODO:
    // LinkQuality,
}

impl SwitchMode {
    fn next_mode(&self) -> Self {
        Self::from(*self as u8 + 1)
    }
}

impl From<u8> for SwitchMode {
    fn from(source: u8) -> Self {
        match source {
            0 => Self::Independent,
            1 => Self::Simultaneous,
            _ => Self::Independent,
        }
        // TODO: Find out why it hangs
        // // debug!("SwitchMode::from {}", source);
        // let mode = SwitchMode::try_from(source).unwrap_or(SwitchMode::Independent);
        // // debug!("{}", source);
        // mode
    }
}

#[embassy_executor::task]
async fn blink(mut ws2812: PioWs2812<'static, PIO1, 0, 1>) {
    loop {
        let color = match ACTIVE_RX.load(Ordering::Relaxed) {
            0 => colors::BLUE,
            1 => colors::GREEN,
            _ => colors::RED,
        };
        let color = brightness(
            gamma([color].iter().cloned()),
            64,
        ).next().unwrap();
        ws2812.write(&[color]).await;
        Timer::after_millis(500).await;
    }
}

// #[embassy_executor::task]
// async fn mode_switcher(mut switch_mode_input: ExtiInput<'static, AnyPin>) {
//     loop {
//         switch_mode_input.wait_for_rising_edge().await;
//         SWITCH_MODE.fetch_update(Ordering::Relaxed, Ordering::Relaxed, |v| {
//             Some(SwitchMode::from(v).next_mode() as u8)
//         }).ok();
//     }
// }

#[embassy_executor::task]
async fn read_rx1(
    uart: UartRx<'static, UART0, uart::Async>,
    input_num: i8,
) {
    read_input(uart, input_num).await
}

#[embassy_executor::task]
async fn read_rx2(
    uart: UartRx<'static, UART1, uart::Async>,
    input_num: i8,
) {
    read_input(uart, input_num).await
}

async fn read_input<T: uart::Instance>(
    mut uart: UartRx<'static, T, uart::Async>,
    input_num: i8,
) {
    let last_rc_packet_tx = PACKETS_QUEUE.sender();
    let mut prev_switch_state = -1i8;

    let mut parser = CrsfPacketReader::default();
    let mut num_uart_errors: u32 = 0;
    let mut num_parser_errors = 0;
    loop {
        let mut buf = [0; 1];
        match uart.read(&mut buf).await {
            Ok(()) => {
                if let Some(raw_packet) = process_input_byte(
                    &mut parser, buf[0], input_num, &mut prev_switch_state, &mut num_parser_errors
                ) {
                    if ACTIVE_RX.load(Ordering::Relaxed) == input_num as i8 {
                        last_rc_packet_tx.send(raw_packet);
                    }
                }
            }
            Err(e) => {
                if num_uart_errors % 1000 == 0 {
                    error!("Error reading RX uart: {}", e);
                }
                parser.reset();
                num_uart_errors += 1;
            }
        }
    }
}

fn process_input_byte(
    parser: &mut CrsfPacketReader,
    byte: u8,
    input_num: i8,
    prev_switch_state: &mut i8,
    num_parser_errors: &mut u32,
) -> Option<OwnedRawPacket> {
    let (raw_packet, _) = parser.push_bytes(&[byte]);
    let Some(raw_packet) = raw_packet else {
        return None;
    };
    match Packet::parse(raw_packet) {
        Ok(Packet { addr: _, payload: PacketPayload::RcChannels(channels) }) => {
            let switch_val = channels[SWITCH_CHANNEL_IX];
            let cur_switch_state = if switch_val > TRIGGER_VAL { 1 } else { 0 };

            let switch_mode = SWITCH_MODE.load(Ordering::Relaxed);
            match switch_mode.into() {
                SwitchMode::Independent => {
                    if *prev_switch_state < 0 {
                        *prev_switch_state = cur_switch_state;
                    } else if *prev_switch_state != cur_switch_state {
                        info!("Active RX: {}", input_num);
                        ACTIVE_RX.store(input_num, Ordering::Relaxed);
                        *prev_switch_state = cur_switch_state;
                    }
                }
                SwitchMode::Simultaneous => {
                    if cur_switch_state != *prev_switch_state {
                        ACTIVE_RX.store(cur_switch_state, Ordering::Relaxed);
                        *prev_switch_state = cur_switch_state;
                    }
                }
            }
        }
        Ok(_) => {}
        Err(e) => {
            if *num_parser_errors % 100 == 0 {
                error!("Error when parsing CRSF packet: {}", e);
            }
            *num_parser_errors += 1;
        }
    }

    Some(raw_packet.to_owned())
}

#[embassy_executor::main]
async fn main(spawner: Spawner) {
    let p = embassy_rp::init(Default::default());

    info!("Starting ELRS real diversity (aircraft side)");

    embassy_rp::bind_interrupts!(struct Irqs {
        UART0_IRQ => uart::InterruptHandler<UART0>;
        UART1_IRQ => uart::InterruptHandler<UART1>;
        PIO0_IRQ_0 => pio::InterruptHandler<PIO0>;
        PIO1_IRQ_0 => pio::InterruptHandler<PIO1>;
    });

    let ws2812 = {
        let Pio { mut common, sm0, .. } = Pio::new(p.PIO1, Irqs);
        let program = PioWs2812Program::new(&mut common);
        PioWs2812::new(
            &mut common, sm0, p.DMA_CH5, p.PIN_16, &program
        )
    };
    spawner.must_spawn(
        blink(ws2812)
    );
    
    let uart_config = {
        let mut cfg = uart::Config::default();
        cfg.baudrate = CRSF_BAUDRATE;
        cfg
    };
    let rx1_uart = uart::UartRx::new(
        p.UART0, p.PIN_13, Irqs, p.DMA_CH0, uart_config
    );
    let rx2_uart = UartRx::new(
        p.UART1, p.PIN_9, Irqs, p.DMA_CH1, uart_config
    );

    let mut fc_uart_tx = {
        let Pio { mut common, sm0, .. } = Pio::new(p.PIO0, Irqs);
        let fc_uart_tx_program = PioUartTxProgram::new(&mut common);
        PioUartTx::new(
            CRSF_BAUDRATE, &mut common, sm0, p.PIN_11, &fc_uart_tx_program
        )
    };

    // let switch_mode_input = ExtiInput::new(
    //     Input::new(p.PC13, Pull::Down).degrade(),
    //     p.EXTI13.degrade()
    // );

    // spawner.spawn(
    //     mode_switcher(switch_mode_input)
    // ).unwrap();
    // spawner.spawn(
    //     blink(p.PC6.degrade())
    // ).unwrap();
    spawner.must_spawn(
        read_rx1(rx1_uart, 0)
    );
    spawner.must_spawn(
        read_rx2(rx2_uart, 1)
    );

    let mut last_rc_packet_rx = PACKETS_QUEUE.receiver().unwrap();
    loop {
        let raw_packet = last_rc_packet_rx.changed().await;
        if let Err(e) = fc_uart_tx.write(&raw_packet.as_slice()).await {
            error!("Error writing to uart: {}", e);
        }
    }
}
