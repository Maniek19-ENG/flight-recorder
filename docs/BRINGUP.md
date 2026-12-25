# First power-up

Do the steps in order and write the measured value next to each one. Stop at the first wrong value.

You need a bench supply with a current limit, a multimeter, an oscilloscope, an SWD probe with a Tag-Connect TC2030 cable or a USB-C cable, and adapters for RS-485 and CAN.

## Before power

1. Print the board 1:1 and lay the motion sensor, barometer and USB socket on it.
2. Check pin 1 of U2 (motion sensor), U3 (barometer), U1 (processor) and the direction of D1, D2, D20 and D21.
3. Measure the resistance from +5V to GND and from +3V3 to GND at the test points. Neither may be a short.

| Step | Do | Expect | Measured |
|---|---|---|---|
| 4 | 8 V at J1, limit 100 mA | well below the limit | |
| 5 | TP2 to TP1 | 4.5 to 5.0 V | |
| 6 | TP3 to TP1 | 3.2 to 3.4 V | |
| 7 | Reverse the leads at J1, 8 V | no current, nothing warm | |
| 8 | USB only, no battery | +3V3 present, no voltage at J1 | |
| 9 | Hold BOOT0, press RESET, `make dfu` | firmware loads | |
| 10 | RS-485 at 460800 baud, board lying still | `$FR1` lines after about 2 s | |
| 11 | Error field in those lines | 0 | |
| 12 | INT1 at TP4 with the oscilloscope | about 208 Hz | |
| 13 | Turn the board on all six sides | about 1 g each time | |
| 14 | Lift the board by 2 m | height changes by about 2 m | |
| 15 | CAN with one other node and both ends terminated | 0x100 and 0x101, ten per second | |
| 16 | Unplug CAN | RS-485 lines go on without gaps | |
| 17 | Supply at 6.5 V and at 15 V | +5V and +3V3 stay in range | |
| 18 | Current at 8 V, idle and sending | note both | |

## Drop test

Pad the board, hang it on a cord and swing it hard enough to exceed 3 g for more than 60 ms. The REC light must come on. Let it lie still for ten seconds, download the log and run `tools/fr1.py decode`. Look for 0 damaged records and 0 gaps.

## Before a flight

Follow the rules of your rocketry club and the local airspace. The recorder must not be the only thing a safe recovery depends on.
