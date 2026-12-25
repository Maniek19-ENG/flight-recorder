# Interfaces

## CAN, 500 kbit/s, 11-bit identifiers, 10 frames of each per second

Values are little endian. Frames are sent once and not repeated.

| ID | Bytes | Content |
|---|---|---|
| 0x100 | 0 | flight state: 0 calibrating, 1 pad, 2 boost, 3 coast, 4 descent, 5 landed |
| | 1 | error bits: 1 motion sensor, 2 barometer, 4 flash, 8 flash full, 16 records lost |
| | 2-3 | height, 0.1 m, signed |
| | 4-5 | vertical speed, 0.1 m/s, signed |
| | 6-7 | acceleration, 0.01 g |
| 0x101 | 0-2 | pressure, Pa |
| | 3 | tilt from the pad direction, degrees |
| | 4-5 | temperature, 0.01 °C, signed |
| | 6-7 | battery, mV |

Nothing is sent while the recorder calibrates, or if a sensor failed at start-up. The ERR light is on in that case.

## RS-485, 460800 baud, 8N1

The same data once per 100 ms as a text line:

```
$FR1,state,errors,time_ms,height_dm,speed_dm_s,acc_cg,battery_mv,next_page*checksum
```

The checksum is the XOR of the characters between `$` and `*`, as in NMEA 0183.

Commands, each ended by a newline, accepted only on the ground:

- `DUMP` answers `DATA <bytes>` and a newline, then sends the used flash unchanged. The recorder does not watch for a launch while it sends.
- `ERASE` erases the whole flash and calibrates again. There is no second question, so download first.

## Log format

One header page of 256 bytes per flight, then pages of eight 32-byte records. The exact fields are in [`firmware/core/logfmt.h`](../firmware/core/logfmt.h). Unused records at the end are filled with 0xFF. Both structures end with a CRC-16 (polynomial 0x1021, start value 0xFFFF).
