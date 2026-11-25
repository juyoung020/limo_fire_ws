"""V2 조립 그림·부품 그림(Workbench). build_v2.build() 뒤에 같은 Blender 에서 부른다.
render(objs_colors, out_png, view_dir, target=None, ortho_scale=None, section=None)"""
import bpy, math, os
from mathutils import Vector, Matrix

def setup(res=(1400, 1000)):
    sc = bpy.context.scene
    sc.render.engine = "BLENDER_WORKBENCH"
    sh = sc.display.shading
    sh.light = "STUDIO"; sh.color_type = "OBJECT"; sh.show_cavity = True; sh.cavity_type = "WORLD"
    sh.show_shadows = False; sh.show_specular_highlight = True; sh.show_object_outline = True
    sc.render.resolution_x, sc.render.resolution_y = res
    sc.render.film_transparent = False
    sc.display.shading.background_type = "VIEWPORT"
    sc.render.image_settings.file_format = "PNG"
    try:
        bpy.context.scene.world.color = (1, 1, 1)
    except Exception:
        pass

def bbox(objs):
    lo = Vector((1e9, 1e9, 1e9)); hi = -lo
    for o in objs:
        for c in o.bound_box:
            w = o.matrix_world @ Vector(c)
            lo = Vector(map(min, lo, w)); hi = Vector(map(max, hi, w))
    return lo, hi

def render(items, out_png, view=(1, -1, 0.6), up=(0, 0, 1), ortho_pad=1.15, target=None):
    """items: [(obj, (r,g,b,a))]. 다른 물체는 숨긴다."""
    setup()
    show = {o for o, _ in items}
    for o in bpy.data.objects:
        if o.type == "MESH":
            o.hide_render = o not in show
    for o, col in items:
        o.color = col
    bpy.context.view_layer.update()
    lo, hi = bbox([o for o, _ in items])
    c = (lo + hi) / 2 if target is None else Vector(target)
    size = (hi - lo).length
    cam_data = bpy.data.cameras.get("V2cam") or bpy.data.cameras.new("V2cam")
    cam = bpy.data.objects.get("V2cam") or bpy.data.objects.new("V2cam", cam_data)
    if cam.name not in bpy.context.scene.collection.objects:
        bpy.context.scene.collection.objects.link(cam)
    cam_data.type = "ORTHO"; cam_data.ortho_scale = size * ortho_pad; cam_data.clip_end = 1e5; cam_data.clip_start = 0.1
    d = Vector(view).normalized()
    cam.location = c + d * size * 3
    cam.rotation_euler = (-d).to_track_quat("-Z", "Y").to_euler()
    bpy.context.scene.camera = cam
    bpy.context.scene.render.filepath = out_png
    bpy.ops.render.render(write_still=True)
    return out_png
