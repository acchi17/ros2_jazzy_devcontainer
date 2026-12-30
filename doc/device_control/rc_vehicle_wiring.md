# RC Vehicle Wiring

## 1. Scope

This document describes the electrical wiring between the batteries, Raspberry Pi, ESC, drive motor, and steering servo of the RC vehicle. For how the control software is structured, see [RC Vehicle Control Architecture Design](../design/rc_vehicle_control_architecture_design.md).

The drive battery and drive motor are the original parts of a purchased RC car. Where a specification is unknown, the last column lists what to check before connecting the part:

| Part | Specification (known) | Assumption (not confirmed) | Check on the actual part |
|---|---|---|---|
| Drive battery | Li-ion, 2 × 14500 cells in series (2S), 7.4 V, 600 mAh | Maximum discharge current is only about 1-3C | Maximum discharge current, not on the label (see section 2.1) |
| ESC | Hobbywing QuicRun WP 1060 Brushed, built-in 6 V / 3 A BEC | - | Jumper settings (see section 2.3) |
| Drive motor | 260-size brushed DC motor, unlabeled, original part of the car | Suitable for 7.4 V, because it came with this battery | Stall current (see section 2.2) |
| Steering servo | 3 wires | Standard RC servo with PWM input that accepts 6 V | Voltage range, and stall current is below 3 A |
| Raspberry Pi battery | - | USB power bank, 5 V output | Output current is at least 3 A at 5 V |
| Raspberry Pi | Pi 4 Model B, 5 V / 3 A input (see [Raspberry Pi Overview](../raspi/raspi_overview.md)) | Uses about 5 W | - |

A BEC (Battery Eliminator Circuit) is a regulator inside the ESC. On this ESC it outputs 6 V on the red wire of the ESC's 3-wire signal cable.

## 2. Battery, motor, and ESC

### 2.1 Drive battery

| Item | Value |
|---|---|
| Voltage, fully charged | 8.4 V (4.2 V per cell) |
| Voltage, nominal | 7.4 V (3.7 V per cell) |
| Voltage, stop using | About 6.6 V (3.3 V per cell); never below 6.0 V |
| Energy | 4.44 Wh |
| Wire polarity | Red +, black - |

**Maximum current.** The label does not give a maximum discharge current or C rating. Small cylindrical Li-ion cells like these often supply much less current than an RC LiPo of the same capacity, in many cases only 1-3C:

```text
max current [A] = 0.6 Ah × C rating      e.g. 1C -> 0.6 A, 3C -> 1.8 A
```

The battery is known to handle the car's original motor and servo, but not a Raspberry Pi in addition. A Pi using about 5 W would draw about 0.8 A from it, which may already be most of what it can supply. The Pi therefore has its own battery.

### 2.2 Drive motor

The motor is an unlabeled 260-size brushed motor. It came with the car and this battery, so it is suitable for 2S (7.4 V) use. Its current is unknown and must be estimated to check it against the battery.

With the motor disconnected, measure the resistance between its terminals at several shaft positions. Use the lowest reading, minus the resistance of the meter leads:

```text
stall current [A] = 8.4 V / resistance [ohm]      e.g. 2.1 ohm -> 4 A
```

This is a rough upper estimate, because low resistances are hard to measure with a multimeter and the battery voltage drops under load. If it is far above the battery's limit from section 2.1, accelerate gently and avoid blocking the wheels.

If the motor is replaced, check the new motor's rated voltage. "260" describes only the case size, and many 260-size motors are rated for about 3 V.

### 2.3 ESC

Values from the [Hobbywing user manual](https://www.hobbywing.com/en/uploads/file/20240315/4806bbdbab8eb9fea0bb26da87d81b00.pdf):

| Item | Value |
|---|---|
| Battery | 2-3S LiPo or 5-9 cell NiMH |
| Forward current, continuous / peak | 60 A / 360 A |
| Reverse current, continuous / peak | 30 A / 180 A |
| BEC output | 6 V / 3 A |
| Low-voltage cutoff, LiPo setting (2S) | 6.5 V |
| Low-voltage cutoff, NiMH setting | Power reduced at 4.5 V, off at 4.0 V |
| Throttle signal loss | Output turns off after 0.1 s |

The ESC is designed for larger 540/550-size motors, so its current rating is not a concern here. However, it will also not limit the current to a level that is safe for this small motor and battery. If the wheels are blocked, stop the throttle immediately.

**Set both jumpers before first use.** The factory settings do not suit this vehicle:

| Jumper | Factory setting | Required setting | How |
|---|---|---|---|
| Batt | NiMH | **LiPo** (also correct for this Li-ion battery) | Put the cap on the left two pins |
| Mode | F/B/R | **F/R** | Remove the cap |

- **Batt:** with the NiMH setting, the ESC would keep running down to 4.0 V, which ruins a 2S Li-ion battery.
- **Mode:** in F/B/R, the first reverse command only brakes. The car reverses only after the throttle returns to neutral and reverse is commanded again. `rc_vehicle_driver` does not perform this sequence, so a direct change from forward to reverse would only brake. In F/R, reverse works immediately.

In F/R mode, the ESC also brakes at full strength in neutral, and nothing delays a sudden change from forward to reverse. Slow down before reversing to protect the motor and gears.

**3-wire signal cable.** This thin cable normally plugs into an RC receiver. Here, the Raspberry Pi replaces the receiver, and the three wires go to different places:

| Wire | Function | Direction | Connect to |
|---|---|---|---|
| White | Throttle signal (PWM) | Into the ESC | Raspberry Pi GPIO27 |
| Red | BEC +, 6 V / 3 A | **Out of the ESC** | Servo V+ only, never the Raspberry Pi |
| Black | GND | Shared reference and return path | Raspberry Pi GND and servo GND, branched (see section 3.1) |

- **White:** carries the throttle command as a pulse repeated at 50 Hz. The pulse width sets the direction and speed; 1500 µs is neutral. It carries almost no current.
- **Red:** is a power output, not an input. The BEC makes 6 V from the drive battery, so this wire is live whenever the ESC is on. Insulate its end if it is not connected.
- **Black:** is the 0 V reference for the white wire's signal, and the return path for the servo current supplied by the red wire. It is connected to the drive battery's negative side inside the ESC.

Do not plug the whole 3-pin connector onto the Raspberry Pi header, because the red wire would put 6 V on a Pi pin. Use separate jumper wires for white and black. See section 3.1 for the wiring steps.

## 3. Wiring diagram

```mermaid
flowchart LR
    BAT["Drive battery<br/>Li-ion 2S 7.4 V"]
    PBANK["Raspberry Pi battery<br/>USB power bank 5 V"]
    PI["Raspberry Pi"]
    ESC["ESC<br/>QuicRun WP 1060<br/>with built-in BEC"]
    MOTOR["Drive motor<br/>260-size brushed DC"]
    SERVO["Steering servo"]
    GND(("GND<br/>junction"))

    BAT ==>|"battery + / -"| ESC
    PBANK ==>|"5 V / GND (USB)"| PI
    ESC ==>|"motor + / -"| MOTOR
    ESC ==>|"red: BEC 6 V"| SERVO
    PI -->|"GPIO27: PWM"| ESC
    PI -->|"GPIO17: PWM"| SERVO
    ESC ===|"black"| GND
    SERVO ===|"black / brown"| GND
    PI ---|"pin 14"| GND
```

Thick lines carry power, including the servo's return current through the GND junction. Thin lines are signals and the signal ground.

There are two independent batteries. Their positive sides are never connected; only their grounds are, through the GND junction.

- **Drive battery:** battery → ESC → motor, and battery → ESC → BEC → servo.
- **Raspberry Pi battery:** USB power bank → Pi.

### 3.1 Branching the ground wire

The ESC's 3-wire cable has only one black wire, but both the servo and the Raspberry Pi need it. Join the three ground wires at one point, the **GND junction**. Only ground is branched; the red wire and both signal wires each run directly from one part to another.

```text
ESC 3-wire cable                                 Servo 3-wire cable
  red   (BEC 6 V) ------------------------------ V+
  black (GND) --------------+------------------- GND
                            |
                            +--- Raspberry Pi pin 14 (GND)

  white (signal) --- Raspberry Pi pin 13 (GPIO27)
                     Raspberry Pi pin 11 (GPIO17) --- signal
```

The easiest junction is a 3-way lever connector (e.g. WAGO 221-413), which joins all wires inserted into it. Soldering the three wires together and covering the joint with heat-shrink tubing also works.

1. Disconnect both batteries.
2. Prepare wires that fit the ESC and servo plugs, such as jumper wires with a male pin on one end, so that the original cables do not need to be cut.
3. Insert these three wires into the lever connector:
   - ESC black
   - servo GND (black or brown)
   - a wire to Raspberry Pi pin 14
4. Connect ESC red directly to servo V+. Do not put it in the GND connector: that would short-circuit the BEC.
5. Connect the signal wires: pin 13 to ESC white, and pin 11 to the servo signal wire.
6. Use a multimeter's continuity mode to check that ESC black, servo GND, and pin 14 are all connected to each other, and that none of them is connected to ESC red.

The servo current flows through the red wire and back through the ESC and servo ground wires, up to 3 A. Keep these wires short and use thicker ones (about 22 AWG) if possible. Avoid a breadboard for them, because its contacts are typically rated for only about 1 A. The wire to the Pi carries almost no current, so a normal jumper wire is enough.

**Do not use the Raspberry Pi as the junction.** All GND pins on the Pi are connected to each other inside the board. Wiring the ESC and servo to two different GND pins therefore also joins their grounds, but it sends the servo current (up to 3 A) through the Pi. This can make the Pi unstable or damage it.

```text
Wrong: the servo current returns through the Pi

  Servo GND ---> Pi pin 9 ===(inside the Pi)=== Pi pin 14 ---> ESC black


Correct: the servo current returns directly to the ESC

  Servo GND ---> GND junction ---> ESC black
                      |
                      +--- Pi pin 14   (almost no current)
```

The arrows show the path of the servo's return current. In the correct wiring, only one wire connects the Pi to the junction, so the servo current has no path through the Pi.

## 4. Connection tables

### 4.1 Power

| From | To | Notes |
|---|---|---|
| Drive battery + / - | ESC battery input + / - | Red is +, black is -. Reversed polarity can destroy the ESC. |
| USB power bank 5 V output | Raspberry Pi USB power input | Use a cable rated for the Pi's current. |
| ESC motor output (blue / yellow) | Drive motor terminals | If the motor turns the wrong way, swap these two wires. |
| ESC BEC + (red wire of the 3-wire cable) | Servo V+ | Do **not** connect to the Raspberry Pi. |

### 4.2 Signals and ground

| Raspberry Pi | Physical pin | To |
|---|---|---|
| GPIO27 | 13 | ESC signal wire |
| GPIO17 | 11 | Servo signal wire |
| GND | 14 | GND junction, which also joins the ESC and servo GND wires (see section 3.1) |

The pin numbers are the defaults of `esc_gpio_pin` and `servo_gpio_pin` in [rc_vehicle_driver_hardware.cpp](../../ros2_ws/src/rc_vehicle_driver/src/rc_vehicle_driver_hardware.cpp). If those parameters change, the wiring must change with them.

### 4.3 Typical 3-wire cable colors

| Function | Common colors |
|---|---|
| Signal | White, yellow, or orange |
| V+ | Red (center wire) |
| GND | Black or brown |

Colors vary by manufacturer, so confirm them in the part's manual.

## 5. Wiring rules

1. **Share one ground.** The two batteries do not share a ground by themselves, so the GND junction in section 3.1 is required. The ESC and servo measure the PWM signal relative to GND. Without a common ground, they may jitter or not respond.
2. **Keep the BEC away from the Raspberry Pi.** Connecting the BEC's red wire to a Pi 5 V pin ties two regulators together, and its 6 V output exceeds the Pi's supply limit. Connecting it to a GPIO pin will damage the Pi, because GPIO pins only tolerate 3.3 V.
3. **Do not power the servo from the Raspberry Pi.** Its current spikes can make the Pi reset.
4. **Never connect the motor to GPIO.** The motor is driven only through the ESC.
5. **Check the signal level.** The Pi outputs 3.3 V PWM. Most RC ESCs and servos accept it, but if one does not respond, add a 3.3 V to 5 V level shifter to its signal wire.
6. **Keep motor wires short and away from signal wires** to reduce electrical noise. If the motor has no noise-suppression capacitors, add a 0.1 µF ceramic capacitor across its terminals.

If the Pi resets while running, check that the power bank and cable can supply enough current. Some power banks also switch off when the current is low.

## 6. Power-on check

Raise the drive wheels off the ground before starting.

1. With both batteries disconnected, use a multimeter to check that:
   - drive battery wiring + and - are not shorted
   - the Pi, ESC, and servo grounds are connected
   - BEC + is not connected to any Pi pin
2. Keep the ESC switch off and connect the drive battery.
3. Start the Pi from the power bank and run the script below to send a neutral signal. Stop `rc_vehicle_driver` first, because only one process can use the pins.
4. Turn the ESC on and wait 3 seconds while it detects the neutral position. The servo should move to center and the motor should stay still.
5. Listen to the beeps: **2 short beeps** mean a 2S battery in LiPo mode, and 1 long beep means the ESC is ready. If you hear 1 short beep, the ESC is set to NiMH: turn it off and fix the Batt jumper. A flashing red LED in neutral means there is no valid throttle signal, or the battery is low.

```python
import time
import lgpio

ESC, SERVO = 27, 17

chip = lgpio.gpiochip_open(0)
for pin, pulse_us in ((ESC, 1500), (SERVO, 1450)):  # neutral / center
    lgpio.gpio_claim_output(chip, pin)
    lgpio.tx_servo(chip, pin, pulse_us, 50)  # 50 Hz

time.sleep(60)  # pulses stop when the script exits
```

The ESC is turned on last because it needs a neutral signal at startup. When shutting down, turn the ESC off **first**, before stopping the software or the Pi. The ESC's signal-loss protection is only a backup.

The pulse widths match the driver's default values, which are placeholders. If the motor creeps or the servo is off-center, calibrate them for the vehicle.

## 7. Battery safety

- Disconnect both batteries before changing any wiring, and whenever the vehicle is not in use.
- Keep the ESC's Batt jumper set to LiPo (see section 2.3).
- Turn the ESC off and disconnect the drive battery after driving. The ESC's low-voltage cutoff stops the motor, but the BEC and servo may keep drawing current.
- Charge the drive battery only with the charger supplied with the car, and do not leave it unattended while charging.
- Stop using the battery if it is dented, swollen, leaking, or unusually hot.
