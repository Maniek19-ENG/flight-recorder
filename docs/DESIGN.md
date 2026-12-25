# Design notes

## Requirements

| Requirement | Value | How it is checked |
|---|---|---|
| Acceleration range | at least ±25 g | datasheet, ±32 g part |
| Sample rate | at least 200 Hz, no gaps | sequence numbers in the log; simulated flights |
| History before launch | at least 0.5 s | log check in the tests |
| Recording time | at least 20 min | 16 MB / (208 × 32 bytes/s) = 42 min |
| Supply | 2S and 3S LiPo, survives reversed leads | bench test, open |
| A dead bus must not stop the recording | no waiting on CAN | code review; bench test, open |

## Parts

LSM6DSO32. Most small motion sensors stop at ±16 g. A small rocket motor can exceed that for a moment, and a clipped accelerometer ruins the speed estimate.

MS5611. Common in hobby altimeters, reads in 2.3 ms at the setting used here, and has a checksum over its calibration data. The firmware refuses to run with a bad checksum. The metal cap has a vent hole: keep it clean, and shade it, because light disturbs the reading.

STM32F072. It has CAN, and its UART can switch an RS-485 driver by itself. There is no floating-point unit; the filter still fits (see the README).

8 MHz crystal. The internal oscillator is specified in percent. CAN at 500 kbit/s needs a few tenths of a percent, so the crystal is not optional. If it fails, the firmware falls back to the internal oscillator and keeps recording; CAN may then not work.

CAN transceiver TJA1051T/3. Its bus side needs 5 V, which is why there is a 5 V rail at all.

## Power

Battery, 1 A fuse, P-channel MOSFET against reversed leads, 5 V buck converter, 3.3 V linear regulator. Battery and USB meet at two Schottky diodes, so neither can push current into the other. After the diode the 5 V rail sits near 4.7 V; the CAN transceiver accepts 4.5 to 5.5 V.

The expected load is about 0.2 A at 5 V. That is an estimate from datasheet figures, not a measurement.

## Layout

Four layers: signals and ground on top, solid ground, 3.3 V, signals and ground at the bottom. Supply on the left, bus connectors on the right, processor in the middle above the USB socket so that the USB pair is short (13.9 and 12.9 mm) and has no vias. The motion sensor sits between the inductor and the processor, about 15 mm from the inductor.

KiCad 10.0.9 reports no electrical rule errors, no design rule errors, no unconnected pins and no difference between schematic and board. Eight warnings remain: the outlines of the edge connectors cross the board edge, which is intended.

Known compromises:

- The 100 nF capacitor for the VBAT pin is 4.6 mm away. The pin is tied to the 3.3 V plane and there is no backup battery, so this is acceptable.
- The CAN transceiver's 5 V capacitor is 3.3 mm from its pin.
- The surge suppressor sits behind the fuse and the MOSFET, not directly at the battery connector.
- There are no fiducials. Ask the assembler to add them on the panel rails.

## Height and speed

On the pad the average accelerometer reading shows which way is up, so the board can be mounted in any direction. It is corrected slowly while waiting, together with the gyroscope offset and the ground pressure. In flight the gyroscope turns that direction along with the rocket. The measured acceleration is projected on it, gravity is subtracted, and a Kalman filter with three states (height, vertical speed, accelerometer offset) merges the result with the barometer.

The time step is measured with a microsecond timer, because the sensor's own clock can be off by a few percent.

## Logging

Records are 32 bytes with a sequence number and a checksum, eight to a flash page. Pages are written one after another and never rewritten, so the end of the log is found by bisection at start-up and a sudden power loss costs at most the pages still in memory.

## Not checked yet

Everything that needs a board: supply under load, sensor readings, real timing, bus signals, current draw. The order of these tests is in [BRINGUP.md](BRINGUP.md).
