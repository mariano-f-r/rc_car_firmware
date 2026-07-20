#![no_std]
#![no_main]

use cortex_m::delay::Delay;
use embedded_hal::digital::OutputPin;
use embedded_hal::pwm::SetDutyCycle;
use panic_rtt_target as _;
use rp_pico::Pins;
use rp_pico::entry;
use rp_pico::hal;
use rp_pico::hal::Adc;
use rp_pico::hal::adc::AdcPin;
use rp_pico::pac;
use rtt_target::rdbg;
use rtt_target::{rprintln, rtt_init_print};

use hal::Clock;
use hal::clocks::init_clocks_and_plls;
use hal::gpio::Pin;
use hal::gpio::PullDown;
use hal::pio::PIOBuilder;
use hal::pio::PIOExt;

use pio_proc::pio_file;

use crate::ppm::PacketBuf;

mod ppm;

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

    let mut delay = Delay::new(core.SYST, clocks.system_clock.freq().to_Hz());

    let pwm_slices = hal::pwm::Slices::new(pac.PWM, &mut pac.RESETS);

    let mut servo_pwm_slice = pwm_slices.pwm0;

    let mut led_pin = pins.led.into_push_pull_output();
    led_pin.set_low();

    servo_pwm_slice.clr_ph_correct();
    servo_pwm_slice.set_top(9999);
    servo_pwm_slice.set_div_int(250);
    servo_pwm_slice.enable();

    let mut servo_pwm_channel = servo_pwm_slice.channel_a;
    servo_pwm_channel.output_to(pins.gpio16);

    let mut esc_pwm_channel = servo_pwm_slice.channel_b;
    esc_pwm_channel.output_to(pins.gpio17);
    esc_pwm_channel.set_duty_cycle(750);

    delay.delay_ms(5000);

    let mut buffer = PacketBuf::new();

    rprintln!("Starting!");

    loop {
        if let Some(val) = rx.read() {
            if let Some(packet) = buffer.push_pop(val) {
                let channel1 = 10 * (packet.channel(0).unwrap() - 20833) / 208;

                let channel_val = (channel1 + 250).try_into().unwrap_or_else(|e| {
                    rdbg!(e);
                    1000
                });

                servo_pwm_channel
                    .set_duty_cycle(channel_val)
                    .expect("Should be able to set duty cycle");

                let channel2 = 5 * (packet.channel(1).unwrap() - 20833) / 208;

                // rdbg!(channel2);

                let channel_val = (channel2 + 500).try_into().unwrap_or_else(|e| {
                    rdbg!(e);
                    750
                });

                // rdbg!(channel_val);

                esc_pwm_channel
                    .set_duty_cycle(channel_val)
                    .expect("Should be able to set duty cycle");
            }
        }
    }
}
