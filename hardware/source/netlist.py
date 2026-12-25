"""FR-1 flight recorder: every part, pin and net.

Pin map (STM32F072CBT6, LQFP-48; firmware/src/board.h uses the same map):
  SPI1 sensors   PA5 SCK, PA6 MISO, PA7 MOSI, PA4 IMU_CS, PB0 BARO_CS, PB1 IMU_INT1
  SPI2 flash     PB13 SCK, PB14 MISO, PB15 MOSI, PB12 FLASH_CS
  CAN            PB8 RX, PB9 TX (AF4)
  RS-485         USART2 PA2 TX, PA3 RX, PA1 DE (hardware driver enable, AF1)
  GNSS header    USART1 PB6 TX, PB7 RX (AF0)
  USB device     PA11 D-, PA12 D+
  Battery sense  PA0 / ADC_IN0, divider 100 k / 22 k
  LEDs           PB3 REC, PB4 ERR (high = on)
  Clock          PF0 / PF1: 8 MHz crystal. CAN needs it: the internal RC oscillator is not accurate enough for 500 kbit/s.
  SWD            PA13, PA14; BOOT0 key for the USB bootloader
No pyro or ejection outputs: this board only records."""
from sch import *
import hwproj

B = hwproj.C.BLOCKS
SHEETS = []

# ---- 1 power
J1 = Box('J1', 'KF2EDGR-3.81-2P', [], [P(1, '+', '+BAT'), P(2, '-', 'GND')], 'Terminal 1x2', title='battery, 6.5-15 V')
F1 = Box('F1', '0451001.MRL', [P(1, '1', '+BAT')], [P(2, '2', '+BAT_F')], 'Fuse', title='1 A very fast, Nano2', prefix='F')
inp = col(row(J1, F1, gap=40),
          col(DI('D1', 'B5819W', '+5V_BUCK', '+5V', 'DS'), DI('D2', 'B5819W', 'VBUS', '+5V', 'DS'), gap=10),
          row(R('R1', '100k', '+VBAT', 'VSENSE'), R('R2', '22k', 'VSENSE', 'GND'), C('C1', '100nF', 'VSENSE', 'GND'), gap=20),
          Note(['D1 / D2: battery or USB feeds +5V, whichever is higher; neither can feed back into the other.',
                'VSENSE = +VBAT x 22 / 122: 15 V reads 2.70 V. 2S and 3S LiPo only.',
                'Load is about 0.2 A at +5V (CAN driving, flash programming), so 1 A is a short-circuit fuse.']))
SHEETS.append(('1 Power', col(row(Block('BATTERY INPUT, SUPPLY OR, SENSE', inp), B['rp'].sheet(), gap=30),
                              row(B['b5'].sheet(), B['ldo'].sheet(), B['tp'].sheet(), gap=30), gap=30)))

# ---- 2 MCU and USB
used = {1: ('VBAT', '+3V3'), 5: ('PF0 OSC_IN', 'OSC_IN'), 6: ('PF1 OSC_OUT', 'OSC_OUT'), 7: ('NRST', 'NRST'),
        8: ('VSSA', 'GND'), 9: ('VDDA', '+3V3'), 10: ('PA0 ADC', 'VSENSE'), 11: ('PA1 DE', 'RS485_DE'),
        12: ('PA2 TX', 'RS485_TX'), 13: ('PA3 RX', 'RS485_RX'), 14: ('PA4', 'IMU_CS'), 15: ('PA5 SCK', 'SENS_SCK'),
        16: ('PA6 MISO', 'SENS_MISO'), 17: ('PA7 MOSI', 'SENS_MOSI'), 18: ('PB0', 'BARO_CS'), 19: ('PB1', 'IMU_INT1'),
        23: ('VSS', 'GND'), 24: ('VDD', '+3V3'), 25: ('PB12', 'FLASH_CS'), 26: ('PB13 SCK', 'FLASH_SCK'),
        27: ('PB14 MISO', 'FLASH_MISO'), 28: ('PB15 MOSI', 'FLASH_MOSI'), 32: ('PA11 USB_DM', 'USB_DN'),
        33: ('PA12 USB_DP', 'USB_DP'), 34: ('PA13 SWDIO', 'SWDIO'), 35: ('VSS', 'GND'), 36: ('VDDIO2', '+3V3'),
        37: ('PA14 SWCLK', 'SWCLK'), 39: ('PB3', 'LED_REC'), 40: ('PB4', 'LED_ERR'), 42: ('PB6 TX', 'GNSS_TX'),
        43: ('PB7 RX', 'GNSS_RX'), 44: ('BOOT0', 'BOOT0'), 45: ('PB8 CAN_RX', 'CAN_RX'), 46: ('PB9 CAN_TX', 'CAN_TX'),
        47: ('VSS', 'GND'), 48: ('VDD', '+3V3')}
names = {2: 'PC13', 3: 'PC14', 4: 'PC15', 20: 'PB2', 21: 'PB10', 22: 'PB11', 29: 'PA8', 30: 'PA9', 31: 'PA10',
         38: 'PA15', 41: 'PB5'}
pins = [P(n, *used[n]) if n in used else P(n, names[n], None) for n in range(1, 49)]
U1 = Box('U1', 'STM32F072CBT6', pins[:24], pins[24:], 'STM32F072CBT6', title='LQFP-48, 128 KB flash, 16 KB RAM')
Y1 = Box('Y1', '8MHz 20pF', [P(1, '1', 'OSC_IN')], [P(2, '2', 'OSC_OUT')], 'Crystal', title='5032, +-10 ppm', prefix='Y')
J3 = Box('J3', 'TC2030 SWD', [P(1, 'VCC', '+3V3'), P(2, 'SWDIO', 'SWDIO'), P(3, 'nRESET', 'NRST'), P(4, 'SWCLK', 'SWCLK'),
                             P(5, 'GND', 'GND'), P(6, 'SWO', None)], [], 'Tag-Connect TC2030', title='SWD pads (no part)')
J4 = HEADER('J4', 'GNSS 1x4', ['+3V3', 'GND', 'GNSS_TX', 'GNSS_RX'], title='external GNSS receiver, pads')
SW1 = Box('SW1', 'TS-1187A BOOT0', [P(1, '1', 'BOOT0')], [P(2, '2', '+3V3')], 'Tactile switch', title='BOOT0 (USB DFU)')
SW2 = Box('SW2', 'TS-1187A RESET', [P(1, '1', 'NRST')], [P(2, '2', 'GND')], 'Tactile switch', title='RESET')
mcu = col(row(U1, col(C('C2', '4.7uF', '+3V3', 'GND'), C('C3', '100nF', '+3V3', 'GND'), C('C4', '100nF', '+3V3', 'GND'),
                      C('C5', '100nF', '+3V3', 'GND'), C('C6', '100nF', '+3V3', 'GND'), C('C7', '10nF', '+3V3', 'GND'),
                      C('C8', '1uF', '+3V3', 'GND'), C('C9', '100nF', 'NRST', 'GND'), Y1, C('C10', '33pF', 'OSC_IN', 'GND'),
                      C('C11', '33pF', 'OSC_OUT', 'GND'), R('R3', '10k', 'BOOT0', 'GND'), gap=8),
                  col(R('R4', '1k', 'LED_REC', 'LED1_A'), LED('LED1', 'green REC', 'LED1_A', 'GND'),
                      R('R5', '1k', 'LED_ERR', 'LED2_A'), LED('LED2', 'green ERR', 'LED2_A', 'GND'), SW1, SW2, J3, J4, gap=10),
              gap=40),
          Note(['C3 at VDD 24, C4 at VDD 48, C5 at VDDIO2 36, C6 at VBAT 1, C7 + C8 at VDDA 9, C2 bulk (ST AN4080).',
                'Crystal load: 33 pF / 2 + about 4 pF stray = 20.5 pF for a 20 pF crystal.']))
J2 = Box('J2', 'USB-C 16P', [P('A4', 'VBUS', 'VBUS'), P('A9', 'VBUS', 'VBUS'), P('B4', 'VBUS', 'VBUS'), P('B9', 'VBUS', 'VBUS'),
                             P('A5', 'CC1', 'USB_CC1'), P('B5', 'CC2', 'USB_CC2'), P('A8', 'SBU1', None), P('B8', 'SBU2', None)],
         [P('A6', 'D+', 'USB_DP'), P('B6', 'D+', 'USB_DP'), P('A7', 'D-', 'USB_DN'), P('B7', 'D-', 'USB_DN'),
          P('A1', 'GND', 'GND'), P('A12', 'GND', 'GND'), P('B1', 'GND', 'GND'), P('B12', 'GND', 'GND'), P('SH', 'SHIELD', 'GND')],
         'USB-C receptacle', title='bench power, DFU, download')
U4 = Box('U4', 'USBLC6-2SC6', [P(1, 'I/O1', 'USB_DP'), P(3, 'I/O2', 'USB_DN'), P(2, 'GND', 'GND')],
         [P(6, 'I/O1', 'USB_DP'), P(4, 'I/O2', 'USB_DN'), P(5, 'VBUS', 'VBUS')], 'USB ESD', title='SOT-23-6')
usb = row(col(J2, U4, gap=30), col(R('R6', '5.1k', 'USB_CC1', 'GND'), R('R7', '5.1k', 'USB_CC2', 'GND'),
                                  C('C12', '4.7uF', 'VBUS', 'GND'), gap=10), gap=40)
SHEETS.append(('2 MCU and USB', row(Block('STM32F072CBT6, CLOCK, KEYS, SWD', mcu), Block('USB-C', usb), gap=30)))

# ---- 3 sensors and flash
U2 = Box('U2', 'LSM6DSO32TR', [P(12, 'CS', 'IMU_CS'), P(13, 'SPC', 'SENS_SCK'), P(14, 'SDI', 'SENS_MOSI'), P(1, 'SDO', 'SENS_MISO'),
                              P(4, 'INT1', 'IMU_INT1'), P(9, 'INT2', None), P(2, 'SDx', 'GND'), P(3, 'SCx', 'GND')],
         [P(8, 'VDD', '+3V3'), P(5, 'VDDIO', '+3V3'), P(6, 'GND', 'GND'), P(7, 'GND', 'GND'), P(10, 'NC', None), P(11, 'NC', None)],
         'IMU', title='+-32 g accelerometer, +-2000 dps gyro')
U3 = Box('U3', 'MS5611-01BA03', [P(4, 'CSB', 'BARO_CS'), P(5, 'CSB', 'BARO_CS'), P(8, 'SCLK', 'SENS_SCK'), P(7, 'SDI', 'SENS_MOSI'),
                                P(6, 'SDO', 'SENS_MISO')],
         [P(1, 'VDD', '+3V3'), P(2, 'PS', 'GND'), P(3, 'GND', 'GND')], 'Barometer', title='PS low = SPI')
sens = col(row(col(U2, U3, gap=30), col(C('C13', '100nF', '+3V3', 'GND'), C('C14', '100nF', '+3V3', 'GND'),
                                       C('C15', '100nF', '+3V3', 'GND'), R('R8', '10k', 'IMU_CS', '+3V3'),
                                       R('R9', '10k', 'BARO_CS', '+3V3'), gap=10), gap=40),
           Note(['C13 at U2 VDD, C14 at U2 VDDIO, C15 at U3 VDD.',
                 'R8 / R9 keep both sensors deselected while the MCU boots. SPI1 at 6 MHz (U2 allows 10 MHz, U3 20 MHz).']))
SHEETS.append(('3 Sensors and flash', row(Block('IMU AND BAROMETER', sens), B['flash'].sheet(), gap=30)))
SHEETS.append(('4 CAN and RS-485', row(B['can'].sheet(), B['rs485'].sheet(), gap=30)))
