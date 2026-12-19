"""Run with FreeCAD Python and a local Servo-sg90.step argument.
Writes a new preview.FCStd and four meshes in the working directory.
"""
import sys
import FreeCAD as App
import Part
import MeshPart
from pathlib import Path

V, R, P = App.Vector, App.Rotation, App.Placement
X, Y, Z = V(1,0,0), V(0,1,0), V(0,0,1)
doc = App.openDocument(str(Path(__file__).resolve().parents[1]/'2wd_robot_refined.FCStd'))
if doc.getObject('CameraMount'):
    def remove_stage(stage):
        for child in list(stage.Group):
            if child.TypeId == "App::Part":
                remove_stage(child)
            else:
                doc.removeObject(child.Name)
        doc.removeObject(stage.Name)
    remove_stage(doc.CameraMount)
servo = Part.read(sys.argv[1])
origin = V(-1.865,-102.805,48.41814)
yaw_base = 5
saddle_level = yaw_base + 31.9
pitch_height = 19
pitch_base = -21.9
arm = 8  # assumed horn screw radius

def box(x,y,z,w,l,h):
    return Part.makeBox(w,l,h,V(x,y,z))

def bore(x,y,z,r,h,axis=Z):
    return Part.makeCylinder(r,h,V(x,y,z),axis)

def rounded(x,y,z,w,l,h,r,axis=Z):
    b = box(x,y,z,w,l,h)
    return b.makeFillet(r,[e for e in b.Edges if abs(e.tangentAt(0).dot(axis))>.99])

def group(parent,name,pos):
    obj = doc.addObject('App::Part',name)
    obj.Placement = P(pos,R())
    if parent:
        parent.addObject(obj)
    return obj

def add(parent,name,shape,pos=V(),rotation=R(),printable=False):
    shape = shape.removeSplitter() if printable else shape.copy()
    assert shape.isValid() and len(shape.Solids)==1, name
    if printable:
        mesh = MeshPart.meshFromShape(Shape=shape,LinearDeflection=.035,
                                      AngularDeflection=.16,Relative=False)
        assert mesh.isSolid(), name
        mesh.write(name+'.stl')
    obj = doc.addObject('Part::Feature',name)
    parent.addObject(obj)
    obj.Shape = shape
    obj.Placement = P(pos,rotation)*obj.Placement
    return obj

def horn():
    hub = bore(0,0,-4.7,3.5,4.7).cut(bore(0,0,-5,2.4,3.01))
    h = hub.fuse(rounded(-2.5,-11,-2,5,22,2,2))
    for y in (-arm,arm):
        h = h.cut(bore(0,y,-3,.8,4))
    return h.cut(bore(0,0,-6,1.1,7))

root = group(None,'CameraMount',origin)
# Ear seats 15.9 above servo bottom. Split the output end for lead exit.
b = rounded(-30,-8,0,60,16,3,4)
for x in (-24,24):
    b = b.cut(bore(x,0,-1,1.75,5))
b = b.fuse(box(-18,-7,3,6.35,14,17.9))
for y in (-7,3.5):
    b = b.fuse(box(11.65,y,3,6.35,3.5,12))
b = b.fuse(box(11.65,-7,15,6.35,14,5.9))
for x in (-13.6,13.6):
    b = b.cut(bore(x,0,12, .8,10))
# Both flange washers sit in shallow pockets on the top face.
for x in (-24,24):
    b = b.cut(bore(x,0,2,3.8,2))
# Upright tie point behind the lead exit.
b = b.fuse(rounded(19,6,0,10,2,12,2,Y).cut(box(22,5,5,4,4,2)))
add(root,'YawBridge',b,printable=True)
add(root,'YawSG90',servo,V(-11.25,0,yaw_base),R(Z,-90))
yaw = group(root,'YawStage',V(5.35,0,saddle_level))
add(yaw,'YawHornReference',horn())

# Pitch servo slides through the window from +X.
s = rounded(-11,-23,0,17,37,3,3)
s = s.fuse(rounded(-9,-23,3,3,37,25,3,X))
s = s.cut(box(-10,-16.95,pitch_height-6.25,5,23.2,12.5))
for y in (-18.95,8.25):
    s = s.cut(bore(-10,y,pitch_height,.8,5,X))
for y in (-arm,arm):
    s = s.cut(bore(0,y,-1,1.1,5))
    s = s.cut(bore(0,y,2,2.2,2))
s = s.cut(bore(0,0,-1,2.5,5))
# Tie slot in the web below the servo.
s = s.cut(box(-10,7,6,5,4,2))
add(yaw,'PitchSaddle',s,printable=True)
add(yaw,'PitchSG90',servo,V(pitch_base,-16.6,pitch_height),R(Y,90))
pitch = group(yaw,'PitchStage',V(pitch_base+31.9,0,pitch_height))
add(pitch,'PitchHornReference',horn(),V(),R(X,90)*R(Y,90))

# Keep the driver path along X open until the camera is installed.
c = rounded(0,-5,-12,3,11,24,2,X)
c = c.fuse(rounded(2,3,-12,32,3,24,2,Y))
for z in (-arm,arm):
    c = c.cut(bore(-1,0,z,1.1,5,X)).cut(bore(2,0,z,2.2,2,X))
c = c.cut(bore(-1,0,0,2.5,5,X))
# USB strain relief, accessible from the rear.
tie_slot = box(29,-2,6,3.5,9,1.8)
c = c.cut(tie_slot)
for x in (7,31):
    c = c.cut(bore(x,2,0,.8,5,Y))
add(pitch,'CameraCradle',c,printable=True)
add(pitch,'XiaoEnvelope',box(10.5,1,-10.5,17,2,21))
add(pitch,'SenseEnvelope',box(11,-6,-5,16,7,10).fuse(bore(19,-10,0,4,5,Y)))

# Removable bezel. The side rails bottom on the cradle to limit compression.
frame = rounded(4,-1,-12,30,4,24,2,Y)
frame = frame.cut(tie_slot)
frame = frame.cut(box(10.2,1,-13,17.6,3,26))
frame = frame.cut(rounded(10,-2,-5.8,18,6,11.6,1,Y))
for z in (-12,10.8):
    for x in (10,25):
        frame = frame.fuse(box(x,0,z,3,3,1.2))
for x in (7,31):
    frame = frame.cut(bore(x,-2,0,1.1,6,Y))
add(pitch,'CameraBezel',frame,printable=True)

# Shaft diameters represent the core inside self-tapped holes. No helical threads.
def screw(length, radius=.78, head=1.85, height=1.4):
    shank = bore(0,0,-length,radius,length)
    cap = bore(0,0,0,head,height)
    cap = cap.makeFillet(.25,[e for e in cap.Edges if e.BoundBox.ZMin>height-.01])
    for w,l in ((.55,2.3),(2.3,.55)):
        cap = cap.cut(box(-w/2,-l/2,height-.65,w,l,1))
    return shank.fuse(cap)

def hexagon(flat,h):
    v = [R(Z,i*60).multVec(V(flat/3**.5,0,0)) for i in range(6)]
    return Part.Face(Part.makePolygon(v+[v[0]])).extrude(Z*h)

washer = bore(0,0,0,3.5,.5).cut(bore(0,0,-1,1.6,3))
nut = hexagon(5.5,2.4).cut(bore(0,0,-1,1.5,5))
bolt = bore(0,0,-10,1.5,10).fuse(bore(0,0,0,2.75,3))
bolt = bolt.cut(hexagon(2.5,2).translated(Z*1.5))
for side,k in [('Left',-1),('Right',1)]:
    for name,shape,z in [('BoltM3',bolt,2.5),('TopWasher',washer,2),
                         ('DeckWasher',washer,-3.5),('NutM3',nut,-5.9)]:
        add(root,side+name,shape,V(24*k,0,z))
    add(root,'YawEar'+side,screw(8),V(13.6*k,0,23.4))
    add(pitch,'BezelScrew'+side,screw(6),V(19+12*k,-1,0),R(X,90))

for end,k in [('Front',-1),('Rear',1)]:
    add(yaw,'PitchEar'+end,screw(6),V(-3.5,-5.35+13.6*k,pitch_height),R(Y,90))
    add(yaw,'SaddleScrew'+end,screw(4),V(0,k*arm,2))
for end,k in [('Lower',-1),('Upper',1)]:
    add(pitch,'CradleScrew'+end,screw(4),V(2,0,k*arm),R(Y,90))
add(yaw,'YawCentre',screw(5,head=2))
add(pitch,'PitchCentre',screw(5,head=2),V(),R(Y,90))
doc.recompute()
doc.saveAs(str(Path('preview.FCStd').resolve()))
