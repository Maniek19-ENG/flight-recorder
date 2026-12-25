"""FR-1 placement, 100 x 50 mm (mm from the top-left corner, y down).
left: battery input, reverse protection, 5 V buck, LDO | centre left: sensors, flash | centre: MCU turned 270 deg so the
USB pins face the USB-C socket on the bottom edge | right: CAN and RS-485 with their terminals on the right edge."""
import hwproj

B = hwproj.C.BLOCKS
UX, UY = 49.0, 28.5


def fixed(api):
    W, H = api.W, api.H
    rb = api.rel_bbox('J2', 0)
    api.put('J2', 50.0, H - ((rb[3] - rb[1]) / 2 - 0.9), rots=(0,), exact=True)
    api.put('U1', UX, UY, rots=(270,), radius=1)
    jp = api.pads('J2')
    api.put('U4', (api.xy(jp['B6'])[0] + api.xy(jp['B7'])[0]) / 2, H - 12.0, rots=(270,), exact=True)
    api.put('J1', 4.75, 13.0, rots=(270,), exact=True)
    api.put(B['can'].r['J'], W - 4.75, 14.0, rots=(90,), exact=True)
    api.put(B['rs485'].r['J'], W - 4.75, 36.0, rots=(90,), exact=True)
    api.put('U2', 34.0, 17.5, rots=(0,), exact=True)
    api.put('U3', 34.0, 7.5, rots=(0,), exact=True)
    api.put('Y1', UX + 2.6, 18.9, rots=(0,), exact=True)


PLACE = (
    [('F1', 12.6, 10.0, 90, 1)] +
    B['rp'].place(20.0, 10.5) + B['b5'].place(11.2, 26.5) + B['ldo'].place(12.0, 43.0) +
    B['flash'].place(33.5, 38.5) +
    B['can'].place(75.9, 14.0, skip=('J',)) + B['rs485'].place(77.0, 36.0, skip=('J',)) +
    [('D1', 21.5, 40.5, 0, 2), ('D2', 21.5, 44.5, 0, 2),
     ('C13', 37.6, 17.5, 90, 1), ('C14', 34.0, 21.0, 0, 1), ('C15', 30.3, 6.5, 270, 1),
     ('R8', 40.0, 17.5, 90, 2), ('R9', 38.6, 9.0, 90, 2),
     ('R1', 42.5, 14.5, 90, 2), ('R2', 44.8, 14.5, 90, 2), ('C1', 44.8, 18.6, 90, 2),
     ('C7', 44.8, 22.4, 90, 1), ('C8', 42.4, 22.4, 90, 1), ('C9', 47.2, 14.8, 90, 1),
     ('C10', 50.3, 15.5, 0, 1), ('C11', 54.0, 15.5, 0, 1),
     ('C4', 57.2, 22.3, 0, 1), ('C6', 52.7, 22.2, 0, 1), ('C3', 42.4, 34.0, 90, 1), ('C2', 42.4, 30.0, 90, 2),
     ('C5', 53.58, 35.72, 270, 0.5), ('R3', 59.5, 25.6, 0, 2),
     ('R4', 59.5, 28.2, 0, 2), ('LED1', 63.4, 28.2, 0, 2), ('R5', 59.5, 30.6, 0, 2), ('LED2', 63.4, 30.6, 0, 2),
     ('SW1', 62.0, 15.0, 0, 2), ('SW2', 62.0, 7.0, 0, 2), ('J3', 61.0, 38.0, 0, 3), ('J4', 50.0, 5.5, 90, 2),
     ('R6', 43.3, 45.0, 90, 2), ('R7', 56.6, 45.0, 90, 2), ('C12', 59.5, 45.0, 90, 2)] +
    B['tp'].place(64.5, 46.5) +
    # tighter than the block defaults: each 100 nF right at its supply pin
    [(B['can'].r['CV'], 70.4, 14.6, 90, 1), (B['rs485'].r['C'], 79.7, 31.7, 0, 1), (B['rs485'].r['RBA'], 84.0, 31.4, 0, 1)])


def copper(api):
    """USB pair, block copper, a ground via under the package at every MCU ground pin"""
    import blocks, copperlib
    blocks.copper(B, api)
    m = api.pads('U1')
    start = copperlib.usbc_esd(api, 'J2', 'U4')
    copperlib.pair_up(api, start, m['33'], m['32'])
    cx = sum(api.xy(m[k])[0] for k in ('1', '13', '25', '37')) / 4
    cy = sum(api.xy(m[k])[1] for k in ('1', '13', '25', '37')) / 4
    for k in ('8', '23', '35', '47'):
        assert m[k].GetNetname() == 'GND'
        x, y = api.xy(m[k])
        dx, dy = (1 if x > cx + 3.5 else -1 if x < cx - 3.5 else 0), (1 if y > cy + 3.5 else -1 if y < cy - 3.5 else 0)
        v = (x - dx * 1.55, y - dy * 1.55)
        api.track('GND', [(x, y), v], w=0.25)
        api.via('GND', *v, d=0.6, drill=0.3)
