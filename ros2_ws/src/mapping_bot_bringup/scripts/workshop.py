"""Build the static Gazebo workshop in metres using the stock simulation systems."""
from pathlib import Path
import sys
import xml.etree.ElementTree as ET


def tag(parent, element, value=None, **attrs):
    node = ET.SubElement(parent, element, attrs)
    node.text = value
    return node


def vec(*values):
    return ' '.join(f'{v:.6g}' for v in values)


def model(label, x=0, y=0, yaw=0):
    global link
    body = tag(world, 'model', name=label)
    tag(body, 'static', 'true')
    tag(body, 'pose', vec(x, y, 0, 0, 0, yaw))
    link = tag(body, 'link', name='structure')


def part(x, y, z, width, depth, height, finish, *, solid=True, pitch=0, roll=0):
    """Place by centre. A zero depth indicates a cylinder with the given diameter."""
    pose = vec(x, y, z, roll, pitch, 0)
    for kind in (['visual', 'collision'] if solid else ['visual']):
        obj = tag(link, kind, name=f'{kind}_{len(link)}')
        tag(obj, 'pose', pose)
        geom = tag(obj, 'geometry')
        if depth:
            tag(tag(geom, 'box'), 'size', vec(width, depth, height))
        else:
            cylinder = tag(geom, 'cylinder')
            tag(cylinder, 'radius', str(width / 2))
            tag(cylinder, 'length', str(height))
        if kind == 'visual':
            mat = tag(obj, 'material')
            if '.' in finish:
                tag(mat, 'ambient', '1 1 1 1')
                tag(mat, 'diffuse', '1 1 1 1')
                metal = tag(tag(mat, 'pbr'), 'metal')
                tag(metal, 'albedo_map', 'materials/' + finish)
                tag(metal, 'roughness', '0.85')
                tag(metal, 'metalness', '0')
            else:
                color = vec(*[(c / 255)**2 for c in bytes.fromhex(finish)], 1)
                tag(mat, 'ambient', color)
                tag(mat, 'diffuse', color)


steel, rubber, zinc = '364550', '212226', 'abb4b2'
orange, teal, cream = 'ea782b', '20787b', 'e6dec9'
wood = 'ash.jpg'


def carton(x, y, base, size=.42):
    z = base + .4 * size
    part(x, y, z, size, size, .8*size, 'be8855')
    part(x, y, z, size*.16, size+.002, .8*size+.002, '956336', solid=False)
    part(x, y-size/2-.002, z, .68*size, .003, .425*size, 'parts.png', solid=False)


def rack(label, x, y, yaw):
    model(label, x, y, yaw)
    for u in (-.96, .96):
        for v in (-.28, .28):
            part(u, v, 1.08, .065, .065, 2.16, steel)
            part(u, v, .08, .09, .09, .16, orange)
        for sign in (-1, 1):
            part(u, 0, 1.08, .035, .035, 2.12, zinc, roll=sign*.26)
    for i, z in enumerate((.14, .7, 1.26, 1.82)):
        part(0, 0, z, 1.92, .59, .06, orange)
        if i != 2:
            carton(-.58, 0, z+.03, .49)
            carton(.04, 0, z+.03, .36)
        if i != 1:
            for j in range(2):
                part(.59, 0, z+.13+j*.2, .49, .47, .2, teal)
                part(.59, 0, z+.21+j*.2, .51, .49, .035, steel)
                part(.59, -.236, z+.14+j*.2, .18, .01, .05, cream, solid=False)


def bench(label, x, y, yaw):
    model(label, x, y, yaw)
    part(0, 0, .88, 1.9, .84, .075, wood)
    for u in (-.84, .84):
        for v in (-.32, .32):
            part(u, v, .42, .07, .07, .84, teal)
        part(u, 0, .22, .055, .64, .055, steel)
    part(0, .32, .24, 1.68, .055, .08, steel)
    part(0, 0, .8, 1.68, .64, .09, steel)
    carton(.52, 0, .918)
    # Bench vise with steel jaws and a sliding handle.
    part(-.57, -.23, .952, .24, 0, .07, steel)
    part(-.57, -.31, 1.025, .12, .36, .09, teal)
    for v in (-.17, -.44):
        part(-.57, v, 1.09, .19, .06, .1, zinc)
    part(-.57, -.505, 1, .016, 0, .29, zinc, pitch=.55)


def chest():
    model('rolling_toolbox', 1.92, -.97, -1.29)
    for u in (-.43, .43):
        for v in (-.21, .21):
            part(u, v, .064, .128, 0, .05, rubber, roll=1.5708)
            part(u, v, .064, .065, 0, .054, zinc, roll=1.5708)
            part(u, v, .064, .024, 0, .06, steel, roll=1.5708)
            part(u, v, .125, .05, .05, .07, zinc)
    part(0, 0, .51, 1.06, .58, .72, '992c22')
    part(0, 0, .89, 1.1, .62, .04, wood)
    for side in (-1, 1):
        part(side*.53, 0, .2, .026, .59, .095, rubber)
        for v in (-.2, .2):
            part(side*.53, v, .8, .14, .03, .035, steel)
        part(side*.6, 0, .8, .032, 0, .49, zinc, roll=1.5708)
    for z, h in ((.3, .24), (.52, .17), (.68, .12), (.8, .09)):
        part(0, -.305, z, .96, .04, h, 'ce402b')
        part(0, -.335, z+h/2-.023, .87, .028, .026, zinc)


def shell():
    model('machine_hall')
    part(0, 0, -.08, 9, 7, .16, 'slab.jpg')
    for side in (-1, 1):
        part(0, side*3.56, 1.65, 9, .12, 3.3, 'brick.jpg')
        part(side*4.56, 0, 1.65, .12, 7.24, 3.3, cream)
        part(side*4.49, 0, .49, .03, 7, .98, teal)
        part(side*4.47, 0, .09, .04, 7, .18, steel)
        for x in (-4.36, -1.55, 1.55, 4.36):
            part(x, side*3.4, 1.65, .16, .2, 3.3, steel)
            part(x, side*3.4, .36, .2, .24, .72, orange)
    for x in (-3, 0, 3):
        part(x, 3.45, 2.05, 2.4, .08, 1.56, steel)
        for u in (-.88, -.294, .294, .88):
            for z in (1.69, 2.41):
                part(x+u, 3.398, z, .55, .03, .68, 'c2dfec')
        part(x, 3.33, 1.26, 2.5, .32, .07, zinc)
    for x in (-4.36, -1.55, 1.55, 4.36):
        part(x, 0, 3.16, .16, 7, .24, steel)
        part(x, 0, 3.04, .24, 7, .035, zinc)
    for y in (-2.03, 2.03):
        part(0, y, 2.85, .12, 0, 9, orange, pitch=1.5708)
        for x in (-4, -1, 2, 4):
            part(x, y, 2.85, .15, 0, .08, steel, pitch=1.5708)
            part(x, y, 3.07, .028, 0, .38, steel)
    # Two doors through a partial-height partition into the receiving bay.
    for y, length in ((-2.84, 1.32), (0, 2.15), (2.84, 1.32)):
        part(-1.55, y, 1.19, .12, length, 2.38, cream)
        part(-1.55, y, .38, .14, length, .76, teal)
        part(-1.55, y, .065, .16, length, .13, steel)
    part(-1.55, 0, 2.49, .16, 7, .22, steel)
    for y in (-2.18, -1.075, 1.075, 2.18):
        part(-1.55, y, 1.19, .18, .09, 2.38, orange)


def populate():
    shell()
    rack('spares', 4.09, .77, -1.5708)
    rack('shipping', -3.02, -3.06, 3.14159)
    rack('inventory', .3, -3.06, 3.14159)
    bench('assembly', 1.26, 1.34, -.17)
    bench('repair', -3.08, 2.8, .15)
    chest()
    model('delivery', 3.16, .58, -1.31)
    for x in (-.43, 0, .43):
        part(x, 0, .058, .092, .8, .116, wood)
    for i in range(6):
        part(0, -.335+i*.134, .13, 1., .118, .028, wood)
    carton(-.22, 0, .144, .5)
    carton(.26, -.12, .144, .38)
    carton(-.22, 0, .544, .35)
    model('packing', -3.15, .14, .44)
    carton(0, 0, 0, .63)
    carton(.08, 0, .504, .42)
    carton(.52, -.15, 0, .37)
    for i, (x, y) in enumerate([(3.88, -2.91), (3.34, -2.46), (-4, 1.17), (.1, 2.9)]):
        model(f'drum_{i}', x, y)
        part(0, 0, .44, .575, 0, .88, ['256092', orange, teal, 'b33926'][i])
        for z in (.018, .29, .59, .875):
            part(0, 0, z, .6, 0, .03, steel)
        part(0, 0, .45, .578, 0, .15, cream)
        part(.18, 0, .895, .07, 0, .03, zinc)


if __name__ == '__main__':
    tree = ET.parse(Path(__file__).resolve().parents[1] / 'worlds/flat.sdf')
    world = tree.find('world')
    for item in world.findall('model'):
        world.remove(item)
    world.find('.//camera_pose').text = '-1.16 -0.74 1.38 0 0.55 0.44'
    scene = tag(world, 'scene')
    tag(scene, 'ambient', '0.58 0.59 0.62 1')
    tag(scene, 'shadows', 'true')
    world.find('light/direction').text = '-0.28 -0.43 -1'
    tag(world.find('light'), 'cast_shadows', 'true')
    fill = tag(world, 'light', name='skylight', type='directional')
    tag(fill, 'direction', '0.62 0.45 -1')
    tag(fill, 'diffuse', '0.62 0.59 0.53 1')
    tag(fill, 'cast_shadows', 'false')
    populate()
    ET.indent(tree)
    tree.write(sys.argv[1], encoding='utf-8', xml_declaration=True)
