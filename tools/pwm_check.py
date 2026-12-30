#!/usr/bin/env python3
"""Send servo/ESC pulses from one Raspberry Pi GPIO pin and change them interactively.

Uses lgTxServo, a software-timed output.
Stop other processes using the pin first: only one process can use a pin.

Requires lgpio (already in the project's container image). On the Raspberry Pi host:
    sudo apt install python3-lgpio

Usage (on the Raspberry Pi, with or without Docker):
    python3 pwm_check.py GPIO [ON_TIME_US] [-f FREQUENCY_HZ] [-c CHIP]

Examples:
    python3 pwm_check.py 27             # ESC: initial ON time 1500 us (default, neutral), 50 Hz
    python3 pwm_check.py 17 1450        # servo: initial ON time 1450 us (center), 50 Hz
    python3 pwm_check.py 17 1450 -f 100 # same, at 100 Hz

ON_TIME_US is how long the pin stays high in each pulse (the pulse width).
While running, enter a new ON time in us (500-2500), or q to stop and quit.
GPIO is the GPIO number, not the physical pin number (GPIO27 is pin 13).
Keep the drive wheels off the ground when testing the ESC.
"""

import argparse

import lgpio

MIN_ON_TIME_US = 500
MAX_ON_TIME_US = 2500
MIN_FREQUENCY_HZ = 40
MAX_FREQUENCY_HZ = 400  # the period must not be shorter than MAX_ON_TIME_US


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
        '-c', '--chip', type=int, default=0, help='gpiochip number (default: %(default)s)')
    return parser.parse_args()


def run(chip, gpio, on_time_us, frequency):
    print(f'Enter an ON time ({MIN_ON_TIME_US}-{MAX_ON_TIME_US} us), or q to quit.')
    while True:
        lgpio.tx_servo(chip, gpio, on_time_us, frequency)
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
    chip = lgpio.gpiochip_open(args.chip)
    try:
        lgpio.gpio_claim_output(chip, args.gpio)
        try:
            run(chip, args.gpio, args.on_time_us, args.frequency)
        except (KeyboardInterrupt, EOFError):
            print()
        finally:
            lgpio.tx_servo(chip, args.gpio, 0, args.frequency)  # 0 us stops the pulses
            lgpio.gpio_free(chip, args.gpio)
    finally:
        lgpio.gpiochip_close(chip)
    print('Pulses stopped.')


if __name__ == '__main__':
    main()
