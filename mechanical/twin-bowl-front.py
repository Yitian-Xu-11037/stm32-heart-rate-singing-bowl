"""Three-part bowl instrument, millimetres. Run with CadQuery 2.8."""
from math import radians, tan
from pathlib import Path
import cadquery as cq

# Layout assumptions: measure rim heights, panel cutouts and servo travel before machining.
LEFT = (80, 32)
RIGHT = (35, 16)
RIM_Z = 51
TILT = 18
WOOD = '#c68b56'
LIGHT = '#e4b47b'
DARK = '#744b34'
INK = '#223132'
GOLD = '#deb052'
TEAL = '#285956'

def box(width, depth, height, x, y, z, corner=0):
    part = cq.Workplane('XY').box(width, depth, height, centered=(True, True, False))
    if corner:
        part = part.edges('|Z').fillet(corner)
    return part.translate((x, y, z))


def disc(radius, height, x, y, z):
    return cq.Workplane('XY').center(x, y).circle(radius).extrude(height).translate((0, 0, z))


def front_bore(radius, depth, x, y, z):
    return cq.Solid.makeCylinder(radius, depth, (x, y, z), (0, 1, 0))


def add(group, name, shape, color):
    group.add(shape, name=name, color=cq.Color(color))


def bowl_surface(radius, height, x, y, z):
    profile = (cq.Workplane('XZ').moveTo(0, 0).lineTo(radius * 0.44, 0)
               .threePointArc((radius * 0.80, height * 0.25), (radius, height))
               .lineTo(radius - 1.9, height)
               .threePointArc((radius * 0.75, height * 0.28), (radius * 0.43, 2.6))
               .lineTo(0, 2.6).close())
    return profile.revolve(360, (0, 0), (0, 1)).translate((x, y, z))


def station(side, dimensions):
    diameter, height = dimensions
    radius = diameter / 2
    x = side * 200
    y = 12 - radius
    group = cq.Assembly(name='CH0_left' if side < 0 else 'CH1_right')
    base = box(120, 150, 15, x, 0, 0, 7)
    channel = box(64, 14, 8, x - side * 30, 45, 3)
    base = base.cut(channel).cut(disc(6, 13, x, 45, 3))
    add(group, 'base_with_cable_path', base, LIGHT)
    bridge = box(50, 26, 15, side * 115, 45, 0)
    add(group, 'wire_duct', bridge.cut(box(52, 14, 8, side * 115, 45, 3)), DARK)
    lift = RIM_Z - 15 - 4 - height
    if lift > 0:
        add(group, 'raised_plinth', disc(radius + 7, lift, x, y, 15), WOOD)
    ring_z = RIM_Z - height - 4
    felt = disc(radius * .67, 4, x, y, ring_z).cut(disc(radius * .22, 4, x, y, ring_z))
    add(group, 'felt', felt, TEAL)
    add(group, 'brass_bowl', bowl_surface(radius, height, x, y, ring_z + 4), GOLD)
    tower = box(50, 45, 96, x, 47.5, 15, 4).cut(box(42, 37, 98, x, 47.5, 14, 2))
    tower = tower.cut(box(16, 9, 55, x, 26, 34, 1))
    add(group, 'servo_tower', tower, WOOD)
    add(group, 'tower_cap', box(50, 45, 4, x, 47.5, 111, 4), LIGHT)
    add(group, 'MG90S_envelope', box(23, 13, 24, x + 7, 48, 74, 1), INK)
    add(group, 'servo_shelf', box(42, 19, 3, x, 52, 71), DARK)
    add(group, 'horn', box(5, 23, 4, x, 31, 79, 1), INK)
    add(group, 'pendulum', disc(1.55, 35, x, 20, 46), GOLD)
    head = cq.Workplane('XY').sphere(5.3).translate((x, 20, 46))
    add(group, 'mallet_at_rest', head, DARK)
    return group


def cable_passage():
    return box(12, 36, 6, 0, -77, 6)


def finger_rest():
    group = cq.Assembly(name='Front_finger_rest')
    # Trim the rear face to meet the inclined console without a gap.
    rear_cut = (cq.Workplane('YZ').polyline([(-75, 0), (-55, 0),
                (-55, 22), (-75 + 22*tan(radians(TILT)), 22)])
                .close().extrude(24, both=True))
    support = box(40, 65, 18, 0, -92.5, 0, 8).edges('>Z').fillet(2)
    support = support.cut(rear_cut).cut(cable_passage())
    support = support.cut(box(22, 26, 15, 0, -99, 4, 2))
    support = support.cut(box(30, 40, 6, 0, -100, 13, 6))
    add(group, 'wood_cradle', support, LIGHT)
    pad = box(30, 40, 5, 0, -100, 13, 6)
    trough = front_bore(26, 46, 0, -123, 41)
    pad = pad.cut(trough).cut(box(9, 6, 6, 0, -99, 12, 1))
    add(group, 'concave_black_insert', pad, '#24282a')
    add(group, 'MAX30102_board_proxy', box(18, 22, 1.6, 0, -99, 11.4, 1), TEAL)
    add(group, 'optical_window', box(8.8, 5.8, 2.1, 0, -99, 13, .9), '#a74431')
    return group


def console():
    group = cq.Assembly(name='central_console')
    def wedge(half_width, inset):
        slope = tan(radians(TILT))
        front = -75 + inset
        return (cq.Workplane('YZ').polyline([(front, 0), (75-inset, 0),
                (75-inset, 96), (front + 96*slope, 96)]).close().extrude(half_width, both=True))

    def tilt(part):
        return part.rotate((0, -75, 0), (1, -75, 0), -TILT)

    def face(w, h, d, x, z, offset=0):
        return tilt(box(w, d, h, x, -75 + offset, z - h/2))

    body = wedge(90, 0).cut(wedge(85, 5).translate((0, 0, 5)))
    body = body.cut(box(182, 14, 8, 0, 45, 3))
    body = body.cut(box(23, 8, 11, 0, 73, 24))
    for x, z, w, h in [(-45, 57, 36, 36), (16, 65, 31, 16)]:
        body = body.cut(face(w, h, 10, x, z, 2))
    for x in (6, 27):
        body = body.cut(tilt(front_bore(4, 10, x, -77, 37)))
    for i in range(6):
        body = body.cut(face(2.5, 22 - abs(i-2.5)*3, 9, 51 + i*4.7, 55, 2))
    add(group, 'hollow_case', body.cut(cable_passage()), WOOD)
    add(group, 'speaker', face(35, 32, 9, 62, 55, 10), INK)
    for x, z, w, h, name in [(-45, 57, 36, 36, 'Xiaozhi'), (16, 65, 31, 16, 'OLED')]:
        add(group, name+'_frame', face(w+5, h+5, 2, x, z, -1), INK)
        add(group, name+'_display', face(w-1, h-1, .5, x, z, -2.25), TEAL)
    for x in (6, 27):
        add(group, 'key_'+str(x), tilt(front_bore(5.6, 3, x, -78, 37)), GOLD)
    lid = box(180, 150 - 96*tan(radians(TILT)), 4, 0, 48*tan(radians(TILT)), 96)
    add(group, 'lift_off_lid', lid, LIGHT)
    for name, x, y, w, d, colour in [('STM32', -41, 2, 78, 82, INK),
            ('ESP32', 42, 26, 65, 28, TEAL), ('PCA9685', 42, -8, 65, 25, '#27647c')]:
        add(group, name+'_placeholder', box(w, d, 2, x, y, 15, 2), colour)
        add(group, name+'_chip', box(16, 13, 3, x, y, 17), '#151c20')
    return group


def build():
    model = cq.Assembly(name='Twin_bowl')
    model.add(station(-1, LEFT))
    model.add(console())
    model.add(finger_rest())
    model.add(station(1, RIGHT))
    return model


if __name__ == '__main__':
    model = build()
    for extension in ('.step', '.glb'):
        model.export(str(Path(__file__).with_suffix(extension)))
