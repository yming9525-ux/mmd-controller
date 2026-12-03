# 附 · VMD 动作 → Rigify 控制器(烘焙成关键帧). 由 00_运行.py 的 步骤 = "VMD" 调用
# 前提: 旧 MMD 骨架还在(第 9 步没删)
#   配置里填 VMD文件, 脚本会临时显示旧骨架、用 mmd_tools 导入 VMD(表情一起导进网格形态键)、烘焙到 Rigify 控制器, 再把旧骨架藏回去
#   VMD文件 留空 = 用旧骨架上已经导好的动作
#   VMD 第 0 帧对到场景第 1 帧(起始帧是 0 的话对到 0), 和 mmd_tools 导出的对法一致
#   注意: 旧骨架隐藏时直接点 mmd_tools 的导入按钮, 它只会导表情, 身体动作静悄悄地没进来
# 做法: 每个 Rigify 控制器在静止姿势下对准它对应的 MMD 骨, 记下相对位置; 逐帧让控制器跟着 MMD 骨走,
#       读出控制器的局部变换写成关键帧, 最后把临时约束和空物体删干净
#   - 躯干: torso 只跟平移(MMD 腰部转轴点的位移), 腰以下/以上的旋转给 spine_fk 各节
#   - 脖子/头、肩、大小臂、手、手指、大小腿、脚、脚趾: 只跟旋转(世界空间); 手臂/手指/腿再用阻尼追踪对准下一节关节
#   - 手脚烘焙到 FK 控制器, 烘完 IK_FK 设成 1(FK). MMD 足IK 算出来的腿姿势会原样落到 FK 上, 脚不会滑
#   - 眼睛烘到 eye_common 的旋转上(新版 rig); 不烘: 头发/裙摆/饰品(交给 MMD 物理或手 K)、表情(本来就在网格形态键上)
# rig 原来有动作的话, 那个动作会加假用户留着, rig 换成新动作「VMD_<动作名>」
# 做过 5B(MMD 骨跟随 Rigify)的: 烘焙时临时拿掉跟随约束的目标、原生足 IK 按 VMD 里的 IK 开关开, 烘完还原; VMD 动作从 MMD 骨架上卸下(加假用户留着),
#   骨架姿势恢复成导入前的样子, 之后由 Rigify 带着走
import bpy, math, os, json
from mathutils import Matrix, Vector

SRC_ARM = CFG['MMD骨架']
RIG     = CFG['rig']
VMD     = CFG.get('VMD文件') or ''
FRAMES  = tuple(CFG['VMD帧范围']) if CFG.get('VMD帧范围') else None
assert SRC_ARM in bpy.data.objects, '旧 MMD 骨架已经删了, 没法转 VMD(要用的话打开删旧骨架前的备份)'
assert not VMD or os.path.exists(VMD), ('找不到 VMD 文件', VMD)
备份('VMD')

assert bpy.context.mode in ('OBJECT', 'POSE'), '先退出编辑模式'
sc = bpy.context.scene; vl = bpy.context.view_layer
arm = bpy.data.objects[SRC_ARM]; rig = bpy.data.objects[RIG]
FOLLOW = json.loads(arm['Rigify跟随']) if 'Rigify跟随' in arm.keys() else None
if FOLLOW:
    old_act = arm.animation_data.action if arm.animation_data else None
    if old_act: old_act.use_fake_user = True
    if VMD and old_act: arm.animation_data.action = None    # 不清的话 mmd_tools 会把 VMD 叠进现有动作(比如导出用的那个)
    if not VMD: old_act = None                               # 用骨架上现成的动作 = 烘完卸下它
    basis = {pb.name: pb.matrix_basis.copy() for pb in arm.pose.bones}
    IKN = {arm.pose.bones[k.split('|')[0]].constraints[k.split('|')[1]].subtarget for k in FOLLOW['原生IK']}
    IKN = {n: arm.pose.bones[n].mmd_ik_toggle for n in IKN if n in arm.pose.bones and hasattr(arm.pose.bones[n], 'mmd_ik_toggle')}
if VMD:
    root = arm.parent if arm.parent and getattr(arm.parent, 'mmd_type', '') == 'ROOT' else None
    # 网格第 5 步后父级已是 rig, 按骨骼修改器找; 选中它表情才会导进形态键
    mmd_meshes = [o for o in bpy.data.objects if o.type == 'MESH' and (o.parent in (arm, rig)
                  or any(m.type == 'ARMATURE' and m.object in (arm, rig) for m in o.modifiers))]
    objs = [x for x in [root, arm] + mmd_meshes if x]
    vis = {x: (x.hide_get(), x.hide_viewport) for x in objs}
    sel = list(bpy.context.selected_objects); act_ob = vl.objects.active
    for x in objs: x.hide_viewport = False; x.hide_set(False)
    for x in sel: x.select_set(False)
    for x in objs: x.select_set(True)
    vl.objects.active = root or arm
    fc0 = sc.frame_current
    sc.frame_set(min(1, sc.frame_start))   # mmd_tools 把 VMD 第 0 帧放在「当前帧」, 不定住的话整段动作会错位
    try:
        bpy.ops.mmd_tools.import_vmd(filepath=VMD, margin=0)
    finally:
        sc.frame_set(fc0)
        for x in objs: x.select_set(False)
        for x, (h, hv) in vis.items(): x.hide_viewport = hv; x.hide_set(h)
        for x in sel:
            try: x.select_set(True)
            except Exception: pass
        vl.objects.active = act_ob
act = arm.animation_data.action if arm.animation_data else None
assert act, '旧 MMD 骨架上没有动作, 先用 mmd_tools 把 VMD 导进来'
f0, f1 = FRAMES or (int(math.floor(act.frame_range[0])), int(math.ceil(act.frame_range[1])))
AB = arm.data.bones; RP = rig.pose.bones

# ---- 对照表: (控制器, MMD 骨, 'LOC' 只跟平移 / 'ROT' 只跟旋转) ----
# aim: 再用阻尼追踪让控制器尾端对准下一节 MMD 骨的头(关节点). MMD 捩骨的扭转轴和骨方向不完全重合,
#      只抄旋转的话手肘会偏几 mm, 一路传到手指
PAIRS = []; AIM = {}
def pair(c, m, mode='ROT', aim=None):
    if c in RP and m in AB:
        PAIRS.append((c, m, mode))
        if aim and aim in AB: AIM[c] = aim
torso_mmd = [n for n in ('上半身', '上半身2', '上半身3') if n in AB]
fks = sorted([pb.name for pb in RP if pb.name.startswith('spine_fk')])
assert len(fks) == len(torso_mmd) + 1, ('脊椎节数对不上', fks, torso_mmd)
pair('torso', '上半身', 'LOC')
for c, m in zip(fks, ['下半身'] + torso_mmd): pair(c, m)
pair('neck', '首', aim='頭'); pair('head', '頭')
# 眼睛: 新版 rig 转 eye_common = 两眼一起转(eye.L 上有「总控转动」), 就把 MMD 目.L 的转动烘到总控上; 旧版 rig 没有这条约束, 不烘
if 'eye.L' in RP and any(x.name == '总控转动' for x in RP['eye.L'].constraints):
    pair('eye_common', '目.L')
for s in 'LR':
    pair('shoulder.' + s, '肩.' + s, aim='腕.' + s)
    pair('upper_arm_fk.' + s, '腕.' + s, aim='ひじ.' + s); pair('forearm_fk.' + s, 'ひじ.' + s, aim='手首.' + s)
    pair('hand_fk.' + s, '手首.' + s)
    for rf, mf in (('f_index', '人指'), ('f_middle', '中指'), ('f_ring', '薬指'), ('f_pinky', '小指')):
        seg = [mf + d + '.' + s for d in '１２３'] + [mf + '先.' + s]
        for k in range(3): pair('%s.0%d.%s' % (rf, k + 1, s), seg[k], aim=seg[k + 1])
    seg = ['親指' + d + '.' + s for d in '０１２'] + ['親指先.' + s]
    for k in range(3): pair('thumb.0%d.%s' % (k + 1, s), seg[k], aim=seg[k + 1])
    pair('thigh_fk.' + s, '足D.' + s, aim='ひざD.' + s); pair('shin_fk.' + s, 'ひざD.' + s, aim='足首D.' + s)
    pair('foot_fk.' + s, '足首D.' + s, aim='足先EX.' + s); pair('toe_fk.' + s, '足先EX.' + s)
print('对照', len(PAIRS), '对')

# ---- 准备: 手脚切 FK, 关物理和网格求值(只为提速, 最后还原) ----
for pb in RP:
    if 'IK_FK' in pb.keys() and pb.name.startswith(('upper_arm_parent', 'thigh_parent')): pb['IK_FK'] = 1.0
w = sc.rigidbody_world; w_on = w.enabled if w else None
if w: w.enabled = False
meshes = [o for o in sc.objects if o.type == 'MESH' and not o.hide_viewport]
for o in meshes: o.hide_viewport = True
keep_frame = sc.frame_current
muted = []
if FOLLOW:
    for pb in arm.pose.bones:
        for x in pb.constraints:
            if x.name == 'Rigify跟随' and x.target:      # 只静音还会成依赖循环, 目标先拿掉
                muted.append((x, x.target, x.subtarget)); x.target = None
    for n in IKN:                         # 原生 IK 按 VMD 里的 IK 开关来(重新赋值触发 mmd_tools 的回调)
        arm.pose.bones[n].mmd_ik_toggle = arm.pose.bones[n].mmd_ik_toggle

# ---- 静止姿势下放好跟随用的空物体 ----
tmp = []
def empty(name, mw, parent=None, bone=None):
    e = bpy.data.objects.new(name, None); sc.collection.objects.link(e); tmp.append(e)
    if parent:
        e.parent = parent
        if bone: e.parent_type = 'BONE'; e.parent_bone = bone
    e.matrix_world = mw
    return e
pp = (arm.data.pose_position, rig.data.pose_position)
arm.data.pose_position = rig.data.pose_position = 'REST'; vl.update()
cons = []
for c, m, mode in PAIRS:
    pb = RP[c]
    for x in [x for x in pb.constraints if x.name.startswith('VMD对位')]: pb.constraints.remove(x)
    rest = rig.matrix_world @ pb.bone.matrix_local
    if mode == 'ROT':
        tgt = empty('VMD对位_' + c, rest, arm, m)
        k = pb.constraints.new('COPY_ROTATION')
    else:
        # 平移: 先用一个只跟位置的空物体抓住 MMD 骨头部, 再挂一个子空物体放在控制器静止位置
        piv = arm.matrix_world @ AB[m].head_local
        a = empty('VMD对位_点_' + c, Matrix.Translation(piv), arm, m)
        g = empty('VMD对位_平移_' + c, Matrix.Translation(piv))
        cl = g.constraints.new('COPY_LOCATION'); cl.target = a
        tgt = empty('VMD对位_' + c, Matrix.Translation(rest.translation), g)
        k = pb.constraints.new('COPY_LOCATION')
    k.name = 'VMD对位'; k.target = tgt; k.owner_space = k.target_space = 'WORLD'
    if c in AIM:
        a = empty('VMD对位_瞄准_' + c, Matrix.Translation(arm.matrix_world @ AB[AIM[c]].head_local), arm, AIM[c])
        k = pb.constraints.new('DAMPED_TRACK'); k.name = 'VMD对位_瞄准'; k.target = a
    cons.append(pb)
arm.data.pose_position, rig.data.pose_position = pp

# ---- 逐帧读控制器的局部变换 ----
N = f1 - f0 + 1; data = {c: [] for c, _, _ in PAIRS}
try:
    for f in range(f0, f1 + 1):
        sc.frame_set(f)
        for c, _, mode in PAIRS:
            pb = RP[c]
            L = rig.convert_space(pose_bone=pb, matrix=pb.matrix, from_space='POSE', to_space='LOCAL')
            data[c].append(L)
finally:
    for pb in cons:
        for x in [x for x in pb.constraints if x.name.startswith('VMD对位')]: pb.constraints.remove(x)
    for e in reversed(tmp): bpy.data.objects.remove(e)
    for o in meshes: o.hide_viewport = False
    if w: w.enabled = w_on
    for x, t, st in muted: x.target = t; x.subtarget = st
    if FOLLOW:
        for n, v in IKN.items(): arm.pose.bones[n].mmd_ik_toggle = v
        for k in FOLLOW['原生IK']:
            b, c = k.split('|'); arm.pose.bones[b].constraints[c].influence = 0.0

# ---- 写关键帧 ----
ad = rig.animation_data or rig.animation_data_create()
if ad.action: ad.action.use_fake_user = True
new = bpy.data.actions.new('VMD_' + act.name)
ad.action = new
def put(c, path, idx, vals):
    fc = new.fcurve_ensure_for_datablock(rig, 'pose.bones["%s"].%s' % (c, path), index=idx, group_name=c)
    fc.keyframe_points.add(N)
    co = [0.0] * (2 * N)
    for i, v in enumerate(vals): co[2 * i] = f0 + i; co[2 * i + 1] = v
    fc.keyframe_points.foreach_set('co', co); fc.update()
for c, _, mode in PAIRS:
    pb = RP[c]; Ms = data[c]
    if mode == 'LOC':
        locs = [M.to_translation() for M in Ms]
        for i in range(3): put(c, 'location', i, [v[i] for v in locs])
        continue
    if pb.rotation_mode == 'QUATERNION':
        qs = []
        for M in Ms:
            q = M.to_quaternion()
            if qs and qs[-1].dot(q) < 0: q.negate()
            qs.append(q)
        for i in range(4): put(c, 'rotation_quaternion', i, [q[i] for q in qs])
    else:
        es = []
        for M in Ms:
            e = M.to_euler(pb.rotation_mode, es[-1] if es else None); es.append(e)
        for i in range(3): put(c, 'rotation_euler', i, [e[i] for e in es])
for c, _, mode in PAIRS:          # 当前姿势里残留的手动变换清零, 免得和关键帧叠加的错觉
    pb = RP[c]; pb.location = (0, 0, 0)
if FOLLOW:
    act.use_fake_user = True; arm.animation_data.action = old_act
    for pb in arm.pose.bones:
        if pb.name in basis: pb.matrix_basis = basis[pb.name]
sc.frame_set(keep_frame)
print('已烘焙', len(PAIRS), '个控制器, 帧', f0, '-', f1, ', rig 的新动作「%s」' % new.name)
