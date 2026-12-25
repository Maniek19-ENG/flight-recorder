"""FR-1 flight recorder board. 100 x 50 mm, 4 layers (In1 GND, In2 3.3 V), SMD on top.

Power tree: J1 battery 6.5-15 V -> F1 1 A -> P-FET reverse protection -> +VBAT -> 5 V buck -> D1 -> +5V <- D2 <- USB VBUS.
+5V feeds the CAN transceiver and the 3.3 V LDO (MCU, sensors, flash, RS-485)."""
import os
import blocks

NAME = 'FR1-Flight-Recorder'
TITLE = 'FR-1 Flight Recorder'
REV = '1.0'
DATE = '2026-12-25'
DESCRIPTION = 'Flight recorder: STM32F072, 32 g IMU, barometer, 16 MB flash, CAN, RS-485, USB-C'
LAYERS = int(os.environ.get('HW_LAYERS', 4))
SMD = True
BOARD = dict(w=100.0, h=50.0, r=2.0)
HOLES = [(3.5, 3.5), (96.5, 3.5), (3.5, 46.5), (96.5, 46.5)]
HOLE_KEEPOUT = 3.5
EDGE_MARGIN = 0.5

REFS = blocks.Refs(R=40, C=40, U=10, D=20, J=10, JP=1, Q=10, L=1, TP=1)
BLOCKS = dict(
    rp=blocks.ReversePmos('RP', REFS, vin_raw='+BAT_F', vout='+VBAT', tvs=True),
    b5=blocks.Buck('B5', REFS, vin='+VBAT', vout='+5V_BUCK', volts=5.0),
    ldo=blocks.Ldo('LDO', REFS, vin='+5V', vout='+3V3'),
    flash=blocks.SpiFlash('FL', REFS, cs='FLASH_CS', clk='FLASH_SCK', di='FLASH_MOSI', do='FLASH_MISO', cs_pullup=True),
    can=blocks.CAN('CAN', REFS, vcc='+5V', vio='+3V3', txd='CAN_TX', rxd='CAN_RX'),
    rs485=blocks.RS485('RS485', REFS, vcc='+3V3', ro='RS485_RX', di='RS485_TX', dir='RS485_DE'),
    tp=blocks.TestPoints('TP', REFS, nets=['GND', '+5V', '+3V3', 'IMU_INT1']),
)
OVERHANG = ['J1', 'J2', BLOCKS['can'].r['J'], BLOCKS['rs485'].r['J']]
POURS = [dict(layer='In1.Cu', net='GND'), dict(layer='In2.Cu', net='+3V3'),
         dict(layer='F.Cu', net='GND'), dict(layer='B.Cu', net='GND')] if LAYERS >= 4 else None

FOOTPRINTS = [
    ('J1', 'Connector_Phoenix_MC', 'PhoenixContact_MC_1,5_2-G-3.81_1x02_P3.81mm_Horizontal'),
    ('J2', 'Connector_USB', 'USB_C_Receptacle_HRO_TYPE-C-31-M-12'),
    ('J3', 'Connector', 'Tag-Connect_TC2030-IDC-NL_2x03_P1.27mm_Vertical'),
    ('J4', 'Connector_PinHeader_2.54mm', 'PinHeader_1x04_P2.54mm_Vertical'),
    ('F1', 'Fuse', 'Fuse_Littelfuse-NANO2-451_453'),
    ('D1,D2', 'Diode_SMD', 'D_SOD-123'),
    ('LED1,LED2', 'LED_SMD', 'LED_0805_2012Metric'),
    ('U1', 'Package_QFP', 'LQFP-48_7x7mm_P0.5mm'),
    ('U2', 'Package_LGA', 'LGA-14_3x2.5mm_P0.5mm_LayoutBorder3x4y'),
    ('U3', 'Package_LGA', 'LGA-8_3x5mm_P1.25mm'),
    ('U4', 'Package_TO_SOT_SMD', 'SOT-23-6'),
    ('Y1', 'Crystal', 'Crystal_SMD_5032-2Pin_5.0x3.2mm'),
    ('R1-R11', 'Resistor_SMD', 'R_0805_2012Metric'),
    ('C1-C15', 'Capacitor_SMD', 'C_0805_2012Metric'),
    ('SW1,SW2', 'Button_Switch_SMD', 'SW_Push_1P1T_XKB_TS-1187A'),
] + blocks.footprints(BLOCKS)
FOOTPRINT_PATCHES = blocks.FOOTPRINT_PATCHES
PARTS_EXTRA = blocks.parts(BLOCKS)
FIELD_NOTES = {'J3': 'Tag-Connect TC2030-IDC-NL pads: no part, the probe cable clips in',
               'J4': 'Pads for a 2.54 mm header, external GNSS receiver (not assembled)',
               'U3': 'Barometer: keep the vent open and shaded from direct light'}

NET_CLASSES = [('Default', 0.2, 0.15), ('Power', 0.5, 0.2, 0.6, 0.3), ('Supply_3V3', 0.3, 0.15, 0.6, 0.3),
               ('GND_tracks', 0.25, 0.15, 0.6, 0.3), ('USB', 0.2, 0.2, 0.6, 0.3)]
NET_CLASS_PATTERNS = ([('Power', p) for p in ('+BAT', '+BAT_F', '+VBAT', '+5V_BUCK', '+5V', 'VBUS')] +
                      blocks.net_class_patterns(BLOCKS) +
                      [('Supply_3V3', '+3V3'), ('GND_tracks', 'GND'), ('USB', 'USB_DP'), ('USB', 'USB_DN'),
                       ('USB', 'USB_CC1'), ('USB', 'USB_CC2')])
RULES = {'min_clearance': 0.15}  # the LGA-14 pads are 0.15 mm apart; the fab's 4-layer limit is lower
ROUTE = dict(critical=['USB_DP', 'USB_DN'])
SHOW_NET_CLASS = ['+VBAT', '+3V3', 'GND', 'USB_DP']

SILK = dict(
    conn={'J1': ('BATT 6.5-15V', {'1': '+', '2': '-'}), 'J2': ('USB', {}), 'J3': ('SWD', {}),
          'J4': ('GNSS', {'1': '3V3', '2': 'GND', '3': 'TX', '4': 'RX'}),
          'TP1': ('GND', {}), 'TP2': ('5V', {}), 'TP3': ('3V3', {}), 'TP4': ('INT1', {}),
          'SW1': ('BOOT0', {}), 'SW2': ('RESET', {}), 'LED1': ('REC', {}), 'LED2': ('ERR', {}),
          BLOCKS['can'].r['J']: ('CAN', {'1': 'H', '2': 'L', '3': 'GND'}),
          BLOCKS['rs485'].r['J']: ('RS-485', {'1': 'A', '2': 'B', '3': 'GND'})},
    free=[('%s %s' % (TITLE, REV), 'B.SilkS', 1.5, 0.2, (50, 25), 30.0)])
JLC = dict(loose=blocks.loose(BLOCKS) + [('Plug 3.81 mm 2P (for J1)', 'P_J1', 'loose, not soldered', 'C440858',
                                          'Cixi Kefa KF2EDGK-3.81-2P', 1, 'Mates KF2EDGR-3.81-2P')], tht='assemble')
GUIDE = dict(
    subtitle='Assembly and connector guide · FR-1 flight recorder · 100 × 50 mm',
    pins={'J1.1': 'Battery +, 2S or 3S LiPo (6.5-15 V), 1 A fuse F1, reverse-protected', 'J1.2': 'Battery -',
          'J4.3': 'MCU transmit to the GNSS receiver (PB6)', 'J4.4': 'MCU receive from the GNSS receiver (PB7)'},
    pinouts=['U1'],
    power_up=['First power-up from a bench supply at 8 V, current limit 100 mA.',
              'Check +5V (about 4.7 V after D1) and +3V3 at the test points before connecting anything else.'],
    footprint_checks=['U2 LGA-14 and U3 LGA-8: pin 1 corner against the datasheet drawing'])
FIRMWARE = dict(mcu='U1', chip='stm32')
