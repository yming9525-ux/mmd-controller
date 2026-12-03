# 第 4 步 · 生成 rig(第一次生成, 以及以后改了 metarig 重新生成, 都用这一步)
# 由 00_运行.py 调用. 处理了实测踩过的三个坑:
#   1. 不能用 temp_override(active_object=metarig) 调 bpy.ops.pose.rigify_generate:
#      Rigify 内部会把活动物体切到 rig, 和覆盖冲突 -> "生成引发了异常", Blender 停在 rig 编辑模式
#   2. metarig 被隐藏时 Rigify 复制不了它 -> AssertionError(temp_obj != metarig), rig 被清成 0 骨
#   3. 失败的生成会留下 <metarig>.001/.002 临时副本, 要清掉
# 注意: 重新生成会把 rig 上摆好的姿势清零(动作关键帧不受影响)
import bpy, traceback

META = CFG['metarig']
assert META in bpy.data.objects, '工程里没有 metarig, 先做第 3 步'
prev_mode = bpy.context.mode
if prev_mode != 'OBJECT': bpy.ops.object.mode_set(mode='OBJECT')
备份('生成')
vl = bpy.context.view_layer

for o in [o for o in bpy.data.objects if o.name.startswith(META + '.')]:   # 坑 3
    d = o.data; print('清掉上次失败留下的临时副本', o.name); bpy.data.objects.remove(o)
    if d and d.users == 0: bpy.data.armatures.remove(d)

meta = bpy.data.objects[META]
meta.hide_set(False); meta.hide_viewport = False                          # 坑 2
for o in bpy.context.selected_objects: o.select_set(False)
vl.objects.active = meta; meta.select_set(True)

from rigify import generate
ok = True
try:
    generate.generate_rig(bpy.context, meta)                              # 坑 1
except Exception:
    ok = False; print(traceback.format_exc()[-2000:])
if bpy.context.mode != 'OBJECT': bpy.ops.object.mode_set(mode='OBJECT')
rig = meta.data.rigify_target_rig
if ok and rig and rig.parent is None and any(abs(rig.matrix_world[i][j] - meta.matrix_world[i][j]) > 1e-6 for i in range(4) for j in range(4)):
    rig.matrix_world = meta.matrix_world.copy()   # rig 的骨是按图纸自身坐标排的, 物体要和图纸放在同一位置朝向
meta.select_set(False); meta.hide_set(True)
if rig:
    rig.show_in_front = True
    vl.objects.active = rig; rig.select_set(True)
assert ok, '生成失败(看上面的报错). 网格没受影响; 改好 metarig 后再跑一次第 4 步'
print('生成成功: %s, %d 根骨, 变形骨 %d' % (rig.name, len(rig.data.bones), sum(1 for b in rig.data.bones if b.use_deform)))
print('metarig 已藏起来(大纲里点眼睛能显示). 第一次生成的话, 下一步: 步骤 = "5"')
