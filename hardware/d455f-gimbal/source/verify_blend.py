import bpy as b
import math
from mathutils import Vector
from mathutils.bvhtree import BVHTree


def scan(scene):
    """Recast against evaluated mount geometry, excluding the drawn rays."""
    deps = b.context.evaluated_depsgraph_get()
    sensor, = (obj for obj in scene.objects if obj.name.startswith('MID-360 scan reference'))
    origin = sensor.matrix_world.translation
    vertices, faces = [], []
    for obj in scene.objects:
        if obj.type != 'MESH' or not any(c.name.startswith(('A  /', 'B  /', 'R  /'))
                                        for c in obj.users_collection):
            continue
        evaluated = obj.evaluated_get(deps)
        mesh = evaluated.to_mesh()
        try:
            offset = len(vertices)
            vertices.extend(evaluated.matrix_world @ v.co for v in mesh.vertices)
            faces.extend([offset+i for i in p.vertices] for p in mesh.polygons)
        finally:
            evaluated.to_mesh_clear()
    assert faces, scene.name
    tree = BVHTree.FromPolygons(vertices, faces)
    hits = count = 0
    for elevation in (-7, -4, 0, 4, 8, 12, 16, 20, 24):
        for yaw in range(6, 45, 2):
            a, e = map(math.radians, (yaw, elevation))
            direction = Vector((math.sin(a), -math.cos(a), math.tan(e))).normalized()
            hits += tree.ray_cast(origin, direction, 430)[0] is not None
            count += 1
    print(scene.name, 'recomputed hits', hits, '/', count)
    return hits, count


for screen in b.data.screens:
    for area in screen.areas:
        for space in area.spaces:
            if space.type == 'FILE_BROWSER' and space.params:
                assert space.params.directory == b'//', screen.name
assert not list(b.utils.blend_paths()), 'Unexpected external resource'
assert len(b.data.scenes)==9
for i,s in enumerate(b.data.scenes):
    assert not s.render.use_stamp_filename, s.name
    b.context.window.scene=s
    b.context.view_layer.update()
    vals=sorted([round(o.matrix_world.translation.z,3) for o in s.objects if 'D455f  |  Silver housing' in o.name])
    print(s.name,vals)
    if i in [0,8]:assert vals==[37.,117.,187.]
    if i in [1,3,5,6]:assert vals==[117.]
    if i in [2,4]:assert vals==[187.]
    if 1 <= i <= 6:
        hits, rays = scan(s)
        assert rays == 180 and (hits > 0 if i != 6 else hits == 0), s.name
        if i in (5, 6):
            assert (hits, rays) == (s['hits'], s['rays']), 'Stale ray data: ' + s.name
    if i==1:
        pivot=next(o for o in s.objects if 'PITCH' in o.name)
        pivot.rotation_euler.x=-math.radians(25)
        b.context.view_layer.update()
        assert abs(pivot.matrix_world.to_euler().x+math.radians(25))<.001
assert '00 • 接口说明' in b.data.texts
print('Passed Blender 5.2 scene checks')
