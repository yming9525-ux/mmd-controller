# 附 · Rigify 动作 → MMD 骨关键帧(导出 VMD/VPD 前用). 前提: 做过 5B(MMD 骨跟随 Rigify)
# mmd_tools 导出读的是骨头自己的数值, 约束算出来的姿势它看不到, 所以逐帧把「跟随后的结果」写回骨头数值并打关键帧
#   - 写回的骨: 跟随对照表里的骨, 去掉付与骨(足D、腕捩1~3 这类由别的骨带着转的, MMD 里自己会算); 付与源不在表里的(目←両目)照写
#   - 不能移动的骨(lock_location)只写旋转
#   - 足ＩＫ/つま先ＩＫ: 按 IK 链末端(ひざ/足首的尾巴)当前位置反推位移(MMD 播放时腿靠它们算)
# 写完骨架上会有新动作「导出_<rig动作名>」, 画面不变(跟随约束还在). 然后用 mmd_tools 导出(选模型根)
import bpy, json

ARM_NAME = CFG['MMD骨架']
FR = CFG.get('导出帧范围')
arm = bpy.data.objects[ARM_NAME]
assert 'Rigify跟随' in arm.keys(), '这个骨架没做过 5B(MMD 骨跟随 Rigify)'
info = json.loads(arm['Rigify跟随']); T = info['对照']; rig = bpy.data.objects[info['rig']]
sc = bpy.context.scene; vl = bpy.context.view_layer
assert bpy.context.mode in ('OBJECT', 'POSE'), '先退出编辑模式'
P = arm.pose.bones

def fuyo(pb):
    # 付与源也在写回表里(足D←足、腕捩1←腕捩)才跳过; 源不写的(目←両目)要写, 不然眼睛转动导不出去
    mb = getattr(pb, 'mmd_bone', None)
    if not (mb and (mb.has_additional_rotation or mb.has_additional_location)): return False
    return (mb.additional_transform_bone or '') in T
EXP = [n for n in T if n in P and not fuyo(P[n])]
IKB = []                                       # (足ＩＫ骨, IK 约束所在骨): MMD IK 让约束骨的尾巴够到 IK 骨
for k in info['原生IK']:
    b, c = k.split('|'); con = P[b].constraints.get(c)
    if con and con.subtarget in P: IKB.append((con.subtarget, b))

if FR: f0, f1 = FR
else:
    ra = rig.animation_data.action if rig.animation_data and rig.animation_data.action else None
    f0, f1 = (int(ra.frame_range[0]), int(ra.frame_range[1])) if ra else (sc.frame_current, sc.frame_current)
ad = arm.animation_data or arm.animation_data_create()
if ad.action: ad.action.use_fake_user = True
ra = rig.animation_data.action if rig.animation_data else None
act = bpy.data.actions.new('导出_' + (ra.name if ra else '姿势')); ad.action = act

def key(pb, f, loc):
    if loc: pb.keyframe_insert('location', frame=f, group=pb.name)
    path = {'QUATERNION': 'rotation_quaternion', 'AXIS_ANGLE': 'rotation_axis_angle'}.get(pb.rotation_mode, 'rotation_euler')
    pb.keyframe_insert(path, frame=f, group=pb.name)

keep = sc.frame_current; prevq = {}
w = sc.rigidbody_world; w_on = w.enabled if w else None
if w: w.enabled = False
# 物理 build 着的话, 物理骨导出的是 Rigify 摆的样子(MMD 播放时开物理会自己算, 关物理就按这个)
trk = [c for pb in P for c in pb.constraints if c.name == 'mmd_tools_rigid_track' and not c.mute]
for c in trk: c.mute = True
try:
    for f in range(f0, f1 + 1):
        sc.frame_set(f)
        for n in EXP:
            pb = P[n]
            L = arm.convert_space(pose_bone=pb, matrix=pb.matrix, from_space='POSE', to_space='LOCAL')
            loc, rot, _ = L.decompose()
            wl = not all(pb.lock_location)
            if wl: pb.location = loc
            if pb.rotation_mode == 'QUATERNION':
                if n in prevq and prevq[n].dot(rot) < 0: rot.negate()
                prevq[n] = rot; pb.rotation_quaternion = rot
            elif pb.rotation_mode == 'AXIS_ANGLE':
                ax, an = rot.to_axis_angle(); pb.rotation_axis_angle = (an, ax.x, ax.y, ax.z)
            else: pb.rotation_euler = rot.to_euler(pb.rotation_mode, pb.rotation_euler)
            key(pb, f, wl)
        for a, b in IKB:
            pb = P[a]; m = pb.matrix.copy(); m.translation = P[b].tail
            pb.location = arm.convert_space(pose_bone=pb, matrix=m, from_space='POSE', to_space='LOCAL').to_translation()
            pb.keyframe_insert('location', frame=f, group=a)
    # 足 IK 开关(写进 VMD 的 IK 帧): 关 = MMD 里腿完全按导出的旋转播, 和 Rigify 一样;
    # 开 = 足ＩＫ 保持开(能在 MMD 里拖脚改), 膝盖可能差一两毫米; つま先ＩＫ 一直关(单骨 IK 只管方向, 会把脚尖拧偏)
    on = CFG.get('导出足IK', '关') == '开'
    for a, _ in IKB:
        pb = P[a]
        if hasattr(pb, 'mmd_ik_toggle') and not (on and 'つま先' not in a):
            pb.mmd_ik_toggle = False; pb.keyframe_insert('mmd_ik_toggle', frame=f0, group=a)
    for k in info['原生IK']:                   # 开关的回调会改原生 IK 影响, 跟随状态下要保持 0
        b, c = k.split('|'); P[b].constraints[c].influence = 0.0
finally:
    for c in trk: c.mute = False
    if w: w.enabled = w_on
    sc.frame_set(keep)
print('已写回', len(EXP), '根骨 +', len(IKB), '根足IK, 帧', f0, '-', f1, ', 骨架动作「%s」; 现在可以用 mmd_tools 导出 VMD/VPD' % act.name)
