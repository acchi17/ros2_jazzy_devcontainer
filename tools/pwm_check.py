#!/usr/bin/env python3
"""Send servo/ESC pulses from one Raspberry Pi GPIO pin and change them interactively.

By default, uses lgTxServo, a software-timed output that works on any GPIO.
With --hardware, uses the Raspberry Pi 4's PWM peripheral (GPIO12, 13, 18, or 19 only).
Stop other processes using the pin first: only one process can use a pin.

Software mode requires lgpio (already in the project's container image). On the
Raspberry Pi host:
    sudo apt install python3-lgpio

Hardware mode must run on the host with sudo, after enabling PWM on the pin:
    sudo dtoverlay pwm pin=18 func=2    # until reboot; GPIO19: func=2, GPIO12/13: func=4

Usage (on the Raspberry Pi):
    python3 pwm_check.py GPIO [ON_TIME_US] [-f FREQUENCY_HZ] [-c CHIP] [--hardware]

Examples:
    python3 pwm_check.py 27             # ESC: initial ON time 1500 us (default, neutral), 50 Hz
    python3 pwm_check.py 17 1450        # servo: initial ON time 1450 us (center), 50 Hz
    python3 pwm_check.py 17 1450 -f 100 # same, at 100 Hz
    sudo python3 pwm_check.py 18 1450 --hardware  # servo on GPIO18, hardware PWM

ON_TIME_US is how long the pin stays high in each pulse (the pulse width).
While running, enter a new ON time in us (500-2500), or q to stop and quit.
GPIO is the GPIO number, not the physical pin number (GPIO27 is pin 13).
Keep the drive wheels off the ground when testing the ESC.
"""

import argparse
from contextlib import contextmanager
from pathlib import Path

MIN_ON_TIME_US = 500
MAX_ON_TIME_US = 2500
MIN_FREQUENCY_HZ = 40
MAX_FREQUENCY_HZ = 400  # the period must not be shorter than MAX_ON_TIME_US
HARDWARE_PWM_CHANNELS = {12: 0, 18: 0, 13: 1, 19: 1}  # GPIO: PWM channel (Raspberry Pi 4)


def int_in_range(low, high):
    def parse(text):
        try:
            value = int(text)
        except ValueError:
            value = None
        if value is None or not low <= value <= high:
            raise argparse.ArgumentTypeError(f"'{text}' is not an integer from {low} to {high}")
        return value
    return parse


parse_on_time = int_in_range(MIN_ON_TIME_US, MAX_ON_TIME_US)


def parse_args():
    parser = argparse.ArgumentParser(
        description='Send servo/ESC pulses from a Raspberry Pi GPIO pin.')
    parser.add_argument(
        'gpio', type=int_in_range(2, 27), help='GPIO number (not the physical pin number)')
    parser.add_argument(
        'on_time_us', type=parse_on_time, nargs='?', default=1500,
        help='initial ON time (pulse width) in us (default: %(default)s)')
    parser.add_argument(
        '-f', '--frequency', type=int_in_range(MIN_FREQUENCY_HZ, MAX_FREQUENCY_HZ), default=50,
        help='pulse frequency in Hz (default: %(default)s)')
    parser.add_argument(
        '-c', '--chip', type=int, default=0,
        help='gpiochip number, or pwmchip number with --hardware (default: %(default)s)')
    parser.add_argument(
        '--hardware', action='store_true', help='use hardware PWM instead of software timing')
    args = parser.parse_args()
    if args.hardware and args.gpio not in HARDWARE_PWM_CHANNELS:
        parser.error(f'--hardware supports only GPIO {sorted(HARDWARE_PWM_CHANNELS)}')
    return args


@contextmanager
def software_pwm(chip_number, gpio, frequency):
    """Yield a function that sets the ON time in us, using lgpio."""
    import lgpio  # not needed in hardware mode

    chip = lgpio.gpiochip_open(chip_number)
    try:
        lgpio.gpio_claim_output(chip, gpio)
        try:
            yield lambda on_time_us: lgpio.tx_servo(chip, gpio, on_time_us, frequency)
        finally:
            lgpio.tx_servo(chip, gpio, 0, frequency)  # 0 us stops the pulses
            lgpio.gpio_free(chip, gpio)
    finally:
        lgpio.gpiochip_close(chip)


@contextmanager
def hardware_pwm(chip_number, gpio, frequency):
    """Yield a function that sets the ON time in us, using the kernel's PWM sysfs files."""
    chip = Path(f'/sys/class/pwm/pwmchip{chip_number}')
    if not chip.exists():
        raise SystemExit(f'{chip} not found. Enable the pwm overlay first (see the file header).')
    channel = HARDWARE_PWM_CHANNELS[gpio]
    pwm = chip / f'pwm{channel}'
    if not pwm.exists():
        (chip / 'export').write_text(str(channel))
    try:
        (pwm / 'period').write_text(str(1_000_000_000 // frequency))  # ns

        def set_on_time(on_time_us):
            (pwm / 'duty_cycle').write_text(str(on_time_us * 1000))  # ns
            (pwm / 'enable').write_text('1')

        try:
            yield set_on_time
        finally:
            (pwm / 'duty_cycle').write_text('0')
            (pwm / 'enable').write_text('0')
    finally:
        (chip / 'unexport').write_text(str(channel))


def run(set_on_time, gpio, on_time_us, frequency):
    print(f'Enter an ON time ({MIN_ON_TIME_US}-{MAX_ON_TIME_US} us), or q to quit.')
    while True:
        set_on_time(on_time_us)
        duty = on_time_us * frequency / 1e6
        print(f'GPIO{gpio}: {on_time_us} us at {frequency} Hz '
              f'(duty {duty:.1%}, average {3.3 * duty:.2f} V)')
        while True:
            text = input('> ').strip()
            if text == 'q':
                return
            try:
                on_time_us = parse_on_time(text)
                break
            except argparse.ArgumentTypeError as e:
                print(e)


def main():
    args = parse_args()
    pwm_output = hardware_pwm if args.hardware else software_pwm
    with pwm_output(args.chip, args.gpio, args.frequency) as set_on_time:
        try:
            run(set_on_time, args.gpio, args.on_time_us, args.frequency)
        except (KeyboardInterrupt, EOFError):
            print()
    print('Pulses stopped.')


if __name__ == '__main__':
    main()
