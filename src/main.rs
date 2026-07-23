#![no_std]
#![no_main]

use core::cell::Cell;
use core::cell::RefCell;

use cortex_m::asm;
use cortex_m::delay::Delay;
use critical_section::Mutex;
use embedded_hal::digital::OutputPin;
use embedded_hal::digital::StatefulOutputPin;
use embedded_hal::pwm::SetDutyCycle;
use panic_rtt_target as _;
use rp_pico::Pins;
use rp_pico::entry;
use rp_pico::hal;
use rp_pico::hal::dma::DMAExt;
use rp_pico::hal::dma::Pace;
use rp_pico::hal::dma::SingleChannel;
use rp_pico::hal::dma::single_buffer;
use rp_pico::pac;
use rp_pico::pac::dma::RegisterBlock;
use rp_pico::pac::interrupt;
use rtt_target::rdbg;
use rtt_target::{rprintln, rtt_init_print};

use hal::Clock;
use hal::clocks::init_clocks_and_plls;
use hal::gpio::Pin;
use hal::gpio::PullDown;
use hal::pio::PIOBuilder;
use hal::pio::PIOExt;

use pio_proc::pio_file;

use crate::ppm::Packet;
use crate::ppm::PacketBuf;

mod ppm;

// static PROCESS_FLAG: Mutex<Cell<bool>> = Mutex::new(Cell::new(false));

#[entry]
fn start() -> ! {
    rtt_init_print!();
    let core = pac::CorePeripherals::take().expect("Should be able to init core peripherals");
    let mut pac = pac::Peripherals::take().expect("Should be able to init normal peripherals");

    let mut doggy = hal::Watchdog::new(pac.WATCHDOG);
    let clocks = init_clocks_and_plls(
        rp_pico::XOSC_CRYSTAL_FREQ,
        pac.XOSC,
        pac.CLOCKS,
        pac.PLL_SYS,
        pac.PLL_USB,
        &mut pac.RESETS,
        &mut doggy,
    )
    .ok()
    .expect("Should be able to init clocks");

    let sio = hal::Sio::new(pac.SIO);

    let pins = Pins::new(
        pac.IO_BANK0,
        pac.PADS_BANK0,
        sio.gpio_bank0,
        &mut pac.RESETS,
    );

    let _pio_pin: Pin<_, hal::gpio::FunctionPio0, PullDown> = pins.gpio6.reconfigure();
    let pin_id = 6;

    let (mut pio0, sm0, _, _, _) = pac.PIO0.split(&mut pac.RESETS);

    let program = pio_file!("/home/mfr/Projects/rc_car_firmware/src/ppm_inverse_polarity.pio");
    let installed = program.program;

    let installed = pio0
        .install(&installed)
        .expect("Should be able to install PIO program");

    // if doesn't work, flip the buffers bit to onlytx
    let (mut sm, mut rx, _) = PIOBuilder::from_installed_program(installed)
        .set_pins(pin_id, 1)
        .side_set_pin_base(pin_id)
        .clock_divisor_fixed_point(1, 0)
        .jmp_pin(pin_id)
        .buffers(hal::pio::Buffers::OnlyRx)
        .build(sm0);

    sm.set_pindirs([
        (pin_id, hal::pio::PinDir::Input),
        // (pin_id + 1, hal::pio::PinDir::Output),
        // (pin_id + 2, hal::pio::PinDir::Output),
    ]);

    let _sm = sm.start();

    rprintln!("State machine started");

    let mut dma_buf = cortex_m::singleton!(DMA_BUF: [u32; 8] = [0u32; 8]).unwrap();

    let dma = pac.DMA.split(&mut pac.RESETS);

    let mut dma_channel0 = dma.ch0;
    dma_channel0.enable_irq0();

    let mut delay = Delay::new(core.SYST, clocks.system_clock.freq().to_Hz());

    let pwm_slices = hal::pwm::Slices::new(pac.PWM, &mut pac.RESETS);

    let mut servo_pwm_slice = pwm_slices.pwm0;

    let mut led_pin = pins
        .led
        .into_push_pull_output_in_state(hal::gpio::PinState::High);

    servo_pwm_slice.clr_ph_correct();
    servo_pwm_slice.set_top(9999);
    servo_pwm_slice.set_div_int(250);
    servo_pwm_slice.enable();

    let mut servo_pwm_channel = servo_pwm_slice.channel_a;
    servo_pwm_channel.output_to(pins.gpio16);

    let mut esc_pwm_channel = servo_pwm_slice.channel_b;
    esc_pwm_channel.output_to(pins.gpio17);
    esc_pwm_channel.set_duty_cycle(750);

    delay.delay_ms(1000);

    let mut buffer = PacketBuf::new();

    rprintln!("Starting DMA version!");

    unsafe {
        pac::NVIC::unmask(interrupt::DMA_IRQ_0);
    }

    // TODO: [X] reorder this so that wfi comes immediately after starting the thing
    loop {
        // my instincts tell me that setting a like this is slow. The fact that a flag is
        // boolean probably means we can forgo it since the data being encoded by it is merely
        // whether to add things to the packetbuf

        let mut dma_cfg = single_buffer::Config::new(dma_channel0, rx, dma_buf);
        dma_cfg.pace(Pace::PreferSource);
        dma_cfg.bswap(false);

        let xfer = dma_cfg.start();

        // NOTE: DMA is so fast that I have to turn on the remote after I start the firmware
        // otherwise the transfer finishes and interrupts before the main thread gets a chance
        asm::wfi();

        (dma_channel0, rx, dma_buf) = xfer.wait();

        let mut new_packet: Option<Packet> = None;
        for i in 0..8 {
            let packet_res = buffer.push_pop(dma_buf[i]);
            if packet_res.is_some() {
                new_packet = packet_res;
            }
        }

        if let Some(p) = new_packet {
            let channel1 = p.channel(0).unwrap() as u16 - 4032;
            // rdbg!(246 + (channel1 >> 2));
            servo_pwm_channel.set_duty_cycle(246 + (channel1 >> 2));

            let channel2 = p.channel(1).unwrap() as u16 - 4032;
            // rdbg!(246 + (channel1 >> 2));
            esc_pwm_channel.set_duty_cycle(498 + (channel2 >> 3));
        }
    }
}

// NOTE: can maybe double pack the stuff in the Input Shift Register for PIO

#[interrupt]
fn DMA_IRQ_0() {
    // SAFETY: This is to get around an annoying API fact that the DMA interface has on the RP2040.
    // I need the transfer struct for an individual transfer to get the ownership of a channel,
    // which only then will I be able to clear the interrupt at the peripheral level (which means
    // clearing it at the vector table level will work too). To bypass this, I just grab the
    // pointer to the raw peripheral, and surgically (I hope) clear the interrupt bit for the
    // channel I'm using, channel 0. This is race free, because the only thing that sets this bit,
    // and accesses this register, is the DMA channel finishing a transaction. However, since these
    // interrupts run only after the transaction is finished, and the next transaction runs after
    // the interrupt, this is entirely safe, as the interrupt provides a short window of time where
    // the register is untouched and can be safely messed with. For added safety, I'm throwing this
    // behind a critical section anyways.

    // rprintln!("Ok this is kind of weird");

    let funny_ptr = pac::DMA::ptr();
    unsafe {
        //critical_section::with(|_| {
        let status = (*funny_ptr).ints0().read().bits();
        if status & (1 << 0) != 0 {
            // Clear the interrupt.
            (*funny_ptr).ints0().write(|w| w.bits(1 << 0));
        }
        //   });
    }

    // rprintln!("IRQ cleared");
}
