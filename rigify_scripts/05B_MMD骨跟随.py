# 第 5B 步(和第 5 步二选一)· 不转权重, 让 MMD 骨跟着 Rigify 走
# 网格继续由 MMD 骨架蒙皮, mmd_tools 的 VMD/VPD 导入导出、表情、物理都照旧能用; Rigify 只当控制层
# 做法:
#   - 每根要跟随的 MMD 骨, 在 rig 里建一根「MMD跟随-<骨名>」辅助骨: 摆在 MMD 骨的静止位置, 父级是对应的 Rigify 骨
#     (骨轴朝向两边不一样, 辅助骨把这个差吃掉, 静止时 MMD 骨零偏移)
#   - MMD 骨加约束「Rigify跟随」(世界空间) 指向辅助骨: 全ての親/センター/自建链条上能移动的骨复制变换, 其余只复制旋转
#   - Rigify 四肢的 IK 拉伸(IK_Stretch 和 IK 骨的 ik_stretch)设成 0: MMD 骨长度固定, 伸缩做不出来
#   - 对应关系: 有权重的骨按第 2 步的 vgmap.json; 大小臂/大小腿整根跟 ORG 骨; 足/ひざ/足首 跟各自的 D 骨同一根;
#     センター 跟 torso, 全ての親 跟 root
#   - MMD 原生足 IK 关掉(影响记在骨架属性里, 移除时还原)
# 物理: 照旧用 mmd_tools 的 build/clean. build 后物理骨(动态刚体)听刚体的, 跟随约束被压在下面; clean 后又跟 Rigify 走
# 辅助骨不在 metarig 里, 重新生成 rig 会被清掉: 装配脚本第 8 段按骨架上记的对照表重建(IK 拉伸也重新关掉)
import bpy, json, os
from mathutils import Matrix

ARM_NAME = CFG['MMD骨架']; RIG_NAME = CFG['rig']; OUT_DIR = CFG['工作文件夹']
HELP = 'MMD跟随-'; CON = 'Rigify跟随'; COLL = 'MMD跟随'
assert bpy.context.mode in ('OBJECT', 'POSE'), '先退出编辑模式'
arm = bpy.data.objects[ARM_NAME]; rig = bpy.data.objects[RIG_NAME]
moved = [o.name for o in bpy.data.objects if o.type == 'MESH' and any(m.type == 'ARMATURE' and m.object == rig for m in o.modifiers)]
assert not moved, ('这些网格已经按第 5 步转到 rig 上了, 5B 要网格留在 MMD 骨架上', moved[:5])
M = json.load(open(os.path.join(OUT_DIR, 'vgmap.json'), encoding='utf-8'))
AB = arm.data.bones; RB = rig.data.bones

# ---- 对照表 MMD 骨 → Rigify 骨 ----
T = {}
for g, d in M['VG'].items():
    if g in AB and d in RB: T[g] = d
for k, lst in M['LIMB'].items():
    if 'ORG-' + k in RB:
        for g in lst:
            if g in AB: T[g] = 'ORG-' + k
def dname(n):
    for s in ('.L', '.R'):
        if n.endswith(s): return n[:-2] + 'D' + s
    return n + 'D'
for b in AB:
    if b.name not in T and dname(b.name) in T: T[b.name] = T[dname(b.name)]
for m, r in (('センター', 'torso'), ('全ての親', 'root')):
    if m in AB and r in RB: T[m] = r
print('对照', len(T), '根 MMD 骨')

# ---- rig 里建辅助骨 ----
vl = bpy.context.view_layer
keep = (vl.objects.active, bpy.context.mode, {o: o.select_get() for o in vl.objects})
for o in vl.objects: o.select_set(False)
rig_hidden = rig.hide_get(); rig.hide_set(False); rig.hide_viewport = False
vl.objects.active = rig; rig.select_set(True)
bpy.ops.object.mode_set(mode='EDIT')
eb = rig.data.edit_bones
RI = rig.matrix_world.inverted()
coll = rig.data.collections.get(COLL) or rig.data.collections.new(COLL)
coll.is_visible = False
for m, r in T.items():
    n = HELP + m
    h = eb.get(n) or eb.new(n)
    loc, rot, sc = (RI @ arm.matrix_world @ AB[m].matrix_local).decompose()
    R3 = rot.to_matrix()      # 新骨长度是 0 时直接赋 matrix 朝向会乱, 头尾和 roll 分开定
    h.head = loc; h.tail = loc + R3.col[1] * max(AB[m].length * sc.y, 1e-3); h.align_roll(R3.col[2])
    h.parent = eb[r]; h.use_connect = False; h.use_deform = False
    h.inherit_scale = 'NONE'  # Rigify IK 拉伸会缩放骨头, MMD 骨不跟缩放(导出的 VMD 也没有缩放)
    for c in list(h.collections): c.unassign(h)
    coll.assign(h)
bpy.ops.object.mode_set(mode='OBJECT')
rig.hide_set(rig_hidden)
vl.objects.active = keep[0]
for o, s in keep[2].items():
    try: o.select_set(s)
    except Exception: pass

# ---- MMD 骨加约束 ----
BODY = ('thumb', 'f_', 'palm', 'hand', 'arm', 'shoulder', 'thigh', 'shin', 'foot', 'toe', 'heel', 'spine', 'neck', 'head', 'pelvis', 'breast', 'jaw', 'eye')
def moves(m):
    if T[m] in ('root', 'torso'): return True
    return not all(arm.pose.bones[m].lock_location) and not any(k in T[m] for k in BODY)
for m in T:
    pb = arm.pose.bones[m]
    for c in [c for c in pb.constraints if c.name == CON]: pb.constraints.remove(c)
    # 身体上的骨只跟旋转, 位置由 MMD 父级链条决定: 画面上就是 MMD 播放时的样子, 导出不会走样
    # (像親指０这种 MMD 里能移动的, Rigify 切 IK/FK 过渡时会被带离手掌几厘米, 不能跟位置)
    # 跟位置的: 全ての親、センター, 以及头发/裙摆/饰品这类自建链条上本来就能移动的骨
    c = pb.constraints.new('COPY_TRANSFORMS' if moves(m) else 'COPY_ROTATION'); c.name = CON
    c.target = rig; c.subtarget = HELP + m; c.owner_space = c.target_space = 'WORLD'
    trk = pb.constraints.find('mmd_tools_rigid_track')      # 物理已经 build 过: 跟随排在物理前面, 物理骨照样听刚体的
    if trk >= 0: pb.constraints.move(len(pb.constraints) - 1, trk)
# Rigify 四肢 IK 拉伸关掉: MMD 骨长度固定, 拉伸/压缩在 MMD 里做不出来
# 只关 IK_Stretch 不够: IK 链骨自己的 ik_stretch(Rigify 设 0.1)让解算器弯腿时把骨缩到 0.95, 脚就够不到 foot_ik
st = 0
for pb in rig.pose.bones:
    if 'IK_Stretch' in pb.keys() and pb['IK_Stretch'] != 0.0: pb['IK_Stretch'] = 0.0; st += 1
    if pb.ik_stretch > 0.0: pb.ik_stretch = 0.0; st += 1
# 拉伸关掉后 Blender 的 IK 解算器少了余量: 手臂在模型里几乎是直的, 解算会卡在伸直状态, 手够不着 hand_ik, 吸附也对不准
# 给 IK 中段骨(MCH-forearm_ik / MCH-shin_ik, 隐藏骨, 不 K 帧)一个 5° 的初始弯曲当解算起点, 够得着时结果和原来一样
import re
from mathutils import Euler
for pb in rig.pose.bones:
    if re.match(r'MCH-(forearm|shin)_ik\.[LR]$', pb.name):
        q = Euler((0.0873, 0, 0)).to_quaternion()
        if pb.rotation_mode == 'QUATERNION': pb.rotation_quaternion = q
        else: pb.rotation_euler = q.to_euler(pb.rotation_mode)
# 原生足 IK: 关掉, 原值记下来
old = json.loads(arm['Rigify跟随']).get('原生IK', {}) if 'Rigify跟随' in arm.keys() else {}   # 重跑时原值用第一次记的
ik = {}
for pb in arm.pose.bones:
    for c in pb.constraints:
        if c.type == 'IK' and any(k in (c.subtarget or '') for k in ('足ＩＫ', 'つま先ＩＫ', '足IK', 'つま先IK')):
            k = '%s|%s' % (pb.name, c.name); ik[k] = old.get(k, c.influence); c.influence = 0.0
arm['Rigify跟随'] = json.dumps({'rig': rig.name, '对照': T, '原生IK': ik}, ensure_ascii=False)
vl.update()

# ---- 静止核对(样条链条的骨本来就有几毫米静止误差, 第 6 步体检里裙摆那种) ----
off = sorted(((arm.pose.bones[m].tail - arm.pose.bones[m].bone.tail_local).length * arm.matrix_world.to_scale().y * 1000, m) for m in T)[::-1]
big = [x for x in off if x[0] > 1.0]
print('MMD 骨跟随 Rigify:', len(T), '根; 静止时骨尾偏 >1mm 的', len(big), '根' + (' (最大 %.1fmm %s)' % big[0] if big else ''),
      '; 原生足 IK 关了', len(ik), '个; 关了 IK 拉伸', st, '处')

# ---- 层级核对: 摆一个测试姿势, 看哪些 MMD 骨的位置跟不上控制器 ----
# 身体骨只跟旋转, 位置靠 MMD 自己的父级链; 如果模型里某根骨挂错了父级(比如右肩挂在上半身2, 左肩挂在上半身3),
# 弯腰时这根骨就会和 Rigify 错开. 这里只报告, 不改模型
from mathutils import Euler
import math
RPB = rig.pose.bones
keep_b = {pb.name: pb.matrix_basis.copy() for pb in RPB}
keep_p = {(pb.name, k): pb[k] for pb in RPB for k in ('IK_FK',) if k in pb.keys()}
def _rest_off():
    return {m: RPB[HELP + m].matrix.inverted() @ (rig.matrix_world.inverted() @ arm.matrix_world @ arm.pose.bones[m].head) for m in T}
vl.update(); off0 = _rest_off()
for (n, k) in keep_p: RPB[n][k] = 1.0
for n, e in (('torso', (10, 0, 20)), ('hips', (15, 10, 0)), ('chest', (20, 15, 10)), ('neck', (15, 0, 10)), ('head', (10, 20, 0)),
             ('shoulder.L', (0, 0, 15)), ('shoulder.R', (0, 0, -15)), ('upper_arm_fk.L', (30, 0, 20)), ('upper_arm_fk.R', (30, 0, -20)),
             ('forearm_fk.L', (40, 0, 0)), ('forearm_fk.R', (40, 0, 0)), ('thigh_fk.L', (-30, 0, 0)), ('thigh_fk.R', (-30, 0, 0)),
             ('shin_fk.L', (40, 0, 0)), ('shin_fk.R', (40, 0, 0))) + tuple((pb.name, (10, 5, 0)) for pb in RPB if pb.name.startswith('spine_fk')):
    if n in RPB:
        q = Euler([math.radians(x) for x in e]).to_quaternion(); pb = RPB[n]
        if pb.rotation_mode == 'QUATERNION': pb.rotation_quaternion = q
        else: pb.rotation_euler = q.to_euler(pb.rotation_mode)
rig.update_tag(); vl.update()
err = {}
for m in T:
    pred = RPB[HELP + m].matrix @ off0[m]
    err[m] = (rig.matrix_world.inverted() @ arm.matrix_world @ arm.pose.bones[m].head - pred).length * rig.matrix_world.to_scale().y * 1000
for n, mb in keep_b.items(): RPB[n].matrix_basis = mb
for (n, k), v in keep_p.items(): RPB[n][k] = v
rig.update_tag(); vl.update()
LIM = 10.0      # Rigify 脊椎是平滑的 B-bone, 下半身/上半身附近本来就会差几毫米, 只报明显挂错的
def _mmd_par(m):
    b = AB[m].parent
    while b and b.name not in T: b = b.parent
    return b.name if b else None
src = sorted(((e, m) for m, e in err.items() if e > LIM and (_mmd_par(m) is None or err.get(_mmd_par(m), 0) <= LIM)), reverse=True)
if src:
    print('!! 层级对不上: 下面这些 MMD 骨摆姿势时会和控制器错开(错开从它开始, 子骨跟着偏)')
    for e, m in src[:10]:
        ch = []; b = AB[m].parent
        while b:
            ch.append(b.name)
            if b.name in T: break
            b = b.parent
        print('   %s 偏 %.1fmm: MMD 里挂在 %s 下, 跟的 %s 在 Rigify 里挂在 %s 下' % (m, e, ' ← '.join(ch) or '无', T[m], RB[T[m]].parent.name if RB[T[m]].parent else '无'))
    print('   多半是模型本身左右挂得不一样(对照另一侧同名骨的父级看看); 要么在 PMX 里改父级, 要么接受这点偏差(导出的 VMD 和画面一致, 只是控制器对不齐)')
else:
    print('层级核对: 测试姿势下所有 MMD 骨都跟得上 (≤%dmm)' % LIM)
