"""Run with FreeCAD Python and an assembled FCStd file as argument."""
import sys
import FreeCAD as App
import Part
import itertools
from pathlib import Path

doc = App.openDocument(str(Path(sys.argv[1]).resolve()))
doc.recompute()
assert not [o.Name for o in doc.Objects if 'Invalid' in o.State]
def features(stage):
    return {o.Name for o in stage.OutListRecursive if o.TypeId == 'Part::Feature'}

all_parts = features(doc.CameraMount)
yaw = features(doc.YawStage)
pitch = features(doc.PitchStage)
shapes = {}
poses = {}
for name in sorted(all_parts):
    obj = doc.getObject(name)
    poses[name] = obj.getGlobalPlacement()
    shapes[name] = obj.Shape.copy()
    shapes[name].Placement = poses[name]
    assert shapes[name].isValid(), name

def clear(a,b,context):
    if a.BoundBox.intersect(b.BoundBox):
        overlap = a.common(b).Volume
        assert overlap < 1e-5, (context,overlap)

for a,b in itertools.combinations(sorted(all_parts),2):
    clear(shapes[a],shapes[b],(a,b))
print('Neutral fit passed',len(shapes),flush=True)

# The two horn axes go through the origins of the articulated subassemblies.
for stage,moving,fixed,axis,limit in (
        (doc.YawStage,yaw,all_parts-yaw,App.Vector(0,0,1),90),
        (doc.PitchStage,pitch,all_parts-pitch,App.Vector(1,0,0),45)):
    pivot = stage.getGlobalPlacement().Base
    for angle in range(-limit,limit+1,5):
        for a in moving:
            sh = shapes[a].copy()
            sh.rotate(pivot,axis,angle)
            for b in fixed:
                clear(sh,shapes[b],(a,b,angle))
    print(stage.Name,'passed',flush=True)

# Test a 4 mm diameter straight driver in installation order.
installed = set()
for batch in (
        all_parts-yaw-{'YawSG90','YawEarLeft','YawEarRight'},
        {'YawSG90','YawEarLeft','YawEarRight'},
        {'PitchSaddle','YawHornReference','YawCentre','SaddleScrewFront','SaddleScrewRear'},
        {'PitchSG90','PitchEarFront','PitchEarRear'},
        {'PitchHornReference','CameraCradle','PitchCentre','CradleScrewUpper','CradleScrewLower'},
        {'XiaoEnvelope','SenseEnvelope','CameraBezel','BezelScrewLeft','BezelScrewRight'}):
    installed.update(batch)
    for name in batch:
        if not any(key in name for key in ('Bolt','Ear','Screw','Centre')):
            continue
        pose = poses[name]
        start = 3 if 'Bolt' in name else 1.4
        driver = Part.makeCylinder(2,50,pose.multVec(App.Vector(0,0,start)),
                                   pose.Rotation.multVec(App.Vector(0,0,1)))
        for other in installed-{name}:
            clear(driver,shapes[other],('driver',name,other))
assert installed == all_parts
print('Driver paths passed')
