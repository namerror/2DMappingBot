"""Run with FreeCAD's Python to regenerate visual meshes and CAD dimensions."""

import FreeCAD as App
import Mesh

import argparse
import json
from pathlib import Path

PACKAGE = Path(__file__).resolve().parents[1]
DEFAULT_CAD = PACKAGE.parents[2] / '2wd_robot' / '2wd_robot_simulation.FCStd'
MM_TO_M = 0.001


def ros_vector(cad_vector):
    return App.Vector(-cad_vector.y, cad_vector.x, cad_vector.z) * MM_TO_M


def xyz(vector):
    return [round(component, 10) for component in vector]


def solids(obj):
    if obj.TypeId == 'App::Part':
        for child in obj.Group:
            yield from solids(child)
    elif hasattr(obj, 'Shape') and obj.Shape.Solids and obj.Visibility:
        yield obj


def members(part, exclude=()):
    for obj in part.Group:
        if obj.Name not in exclude:
            yield from solids(obj)


def export_visual(output, name, objects, pivot):
    triangles = []
    for obj in objects:
        shape = obj.Shape.copy()
        shape.Placement = obj.getGlobalPlacement()
        vertices, faces = shape.tessellate(0.20)
        transformed = [ros_vector(vertex - pivot) for vertex in vertices]
        triangles.extend(tuple(transformed[index] for index in face) for face in faces)
    if not triangles:
        raise ValueError(f'No visual geometry found for {name}')
    Mesh.Mesh(triangles).write(str(output / f'{name}.stl'))


def export(cad_path):
    document = App.openDocument(str(cad_path.resolve()))
    document.recompute()
    if any('Invalid' in obj.State for obj in document.Objects):
        raise ValueError(f'FreeCAD contains invalid objects in {cad_path}')

    def pivot(name):
        return document.getObject(name).getGlobalPlacement().Base

    left = pivot('WheelPositive')
    right = pivot('WheelNegative')
    base = (left + right) * 0.5
    caster_swivel = pivot('CasterFork')
    caster_axle = pivot('CasterWheel')
    camera_yaw = pivot('YawStage')
    camera_pitch = pivot('PitchStage')
    camera = document.SenseEnvelope
    camera_shape = camera.Shape.copy()
    camera_shape.Placement = camera.getGlobalPlacement()
    # The camera envelope has one cylindrical lens along the CAD Y axis.
    lens = next(face.Surface for face in camera_shape.Faces
                if face.Surface.__class__.__name__ == 'Cylinder')
    optical_origin = App.Vector(lens.Center.x, camera_shape.BoundBox.YMin, lens.Center.z)

    output = PACKAGE / 'meshes'
    output.mkdir(exist_ok=True)
    for name, objects, origin in (
        ('chassis', members(document.Chassis, ('CameraMount',)), base),
        ('left_wheel', solids(document.WheelPositive), left),
        ('right_wheel', solids(document.WheelNegative), right),
        ('caster_fork', members(document.CasterFork, ('CasterWheel',)), caster_swivel),
        ('caster_wheel', solids(document.CasterWheel), caster_axle),
        ('camera_base', members(document.CameraMount, ('YawStage',)), base),
        ('camera_yaw', members(document.YawStage, ('PitchStage',)), camera_yaw),
        ('camera_pitch', members(document.PitchStage), camera_pitch),
    ):
        export_visual(output, name, objects, origin)

    joints = {
        'left_wheel': xyz(ros_vector(left - base)),
        'right_wheel': xyz(ros_vector(right - base)),
        'caster_swivel': xyz(ros_vector(caster_swivel - base)),
        'caster_wheel': xyz(ros_vector(caster_axle - caster_swivel)),
        'camera_yaw': xyz(ros_vector(camera_yaw - base)),
        'camera_pitch': xyz(ros_vector(camera_pitch - camera_yaw)),
        'camera': xyz(ros_vector(optical_origin - camera_pitch)),
    }
    geometry = {
        'joints': joints,
        'wheel_separation': round(abs(joints['left_wheel'][1] - joints['right_wheel'][1]), 10),
        'wheel_radius': round(document.TirePositive.Radius.Value * MM_TO_M, 10),
        'wheel_width': round(document.TirePositive.Height.Value * MM_TO_M, 10),
        'caster_radius': round(document.CasterTire.Radius.Value * MM_TO_M, 10),
        'caster_width': round(document.CasterTire.Height.Value * MM_TO_M, 10),
    }
    (PACKAGE / 'urdf' / 'cad_geometry.yaml').write_text(json.dumps(geometry, indent=2) + '\n')


if __name__ == '__main__':
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('cad', nargs='?', type=Path, default=DEFAULT_CAD)
    export(parser.parse_args().cad)
