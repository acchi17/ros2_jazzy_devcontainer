#!/usr/bin/env python3
"""Send servo/ESC pulses from one Raspberry Pi GPIO pin and change them interactively.

Uses lgTxServo, the same software-timed output as rc_vehicle_driver.
Stop rc_vehicle_driver first: only one process can use a pin.
"""

import argparse

import lgpio

MIN_PULSE_US = 500
MAX_PULSE_US = 2500
MIN_FREQUENCY_HZ = 40
MAX_FREQUENCY_HZ = 400  # the period must not be shorter than MAX_PULSE_US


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


parse_pulse = int_in_range(MIN_PULSE_US, MAX_PULSE_US)


def parse_args():
    parser = argparse.ArgumentParser(
        description='Send servo/ESC pulses from a Raspberry Pi GPIO pin.')
    parser.add_argument(
        'gpio', type=int_in_range(2, 27), help='GPIO number (not the physical pin number)')
    parser.add_argument(
        'pulse', type=parse_pulse, nargs='?', default=1500,
        help='initial pulse width in us (default: %(default)s)')
    parser.add_argument(
        '-f', '--frequency', type=int_in_range(MIN_FREQUENCY_HZ, MAX_FREQUENCY_HZ), default=50,
        help='pulse frequency in Hz (default: %(default)s)')
    parser.add_argument(
        '-c', '--chip', type=int, default=0, help='gpiochip number (default: %(default)s)')
    return parser.parse_args()


def run(chip, gpio, pulse, frequency):
    print(f'Enter a pulse width ({MIN_PULSE_US}-{MAX_PULSE_US} us), or q to quit.')
    while True:
        lgpio.tx_servo(chip, gpio, pulse, frequency)
        duty = pulse * frequency / 1e6
        print(f'GPIO{gpio}: {pulse} us at {frequency} Hz '
              f'(duty {duty:.1%}, average {3.3 * duty:.2f} V)')
        while True:
            text = input('> ').strip()
            if text == 'q':
                return
            try:
                pulse = parse_pulse(text)
                break
            except argparse.ArgumentTypeError as e:
                print(e)


def main():
    args = parse_args()
    chip = lgpio.gpiochip_open(args.chip)
    try:
        lgpio.gpio_claim_output(chip, args.gpio)
        try:
            run(chip, args.gpio, args.pulse, args.frequency)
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
