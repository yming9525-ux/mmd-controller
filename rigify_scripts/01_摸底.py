# 第 1 步 · 摸底(只读, 不改工程): 导出 MMD 骨架 + 每根骨的权重统计 + 脚后跟位置
# 由 00_运行.py 调用. 输出: 工作文件夹/mmd_bones.json, heel.json, frame.json
# 坐标用「角色自身坐标」: 去掉 MMD 骨架物体(连同它的父级)的位移和旋转, 保留缩放.
#   角色在场景里被挪过、转过(比如摆镜头时转了根物体)也照样是正面朝 -Y 站在原点, 后面按朝向算的滚转、膝盖轴才不会歪.
#   这个位移+旋转存进 frame.json, 第 3 步把 metarig 放回同样的位置和朝向
import bpy, json, collections, os
from mathutils import Matrix

OUT = CFG["工作文件夹"]
assert CFG["MMD骨架"] in bpy.data.objects, ("工程里找不到叫「%s」的物体, 检查配置里的 MMD骨架" % CFG["MMD骨架"])
arm = bpy.data.objects[CFG["MMD骨架"]]
assert arm.type == 'ARMATURE', ("「%s」不是骨架" % arm.name)
_loc, _rot, _sc = arm.matrix_world.decompose()
FRAME = Matrix.LocRotScale(_loc, _rot, None)          # 角色自身坐标 -> 世界
IF = FRAME.inverted()
mw = IF @ arm.matrix_world                            # 骨架 -> 角色自身坐标(只剩缩放)

# 标准骨检查: 缺了这些, 后面的身体映射做不了
need = ['下半身', '上半身', '上半身2', '首', '頭']
for s in 'LR':
    need += [x + '.' + s for x in ('肩', '腕', 'ひじ', '手首', '足D', 'ひざD', '足首D', '足先EX',
                                   '親指０', '親指１', '親指２', '親指先', '人指１', '中指１', '薬指１', '小指１', '中指先')]
miss = [n for n in need if n not in arm.data.bones]
assert not miss, ("这个骨架缺 MMD 标准骨(一般是没加「準標準ボーン」), 先用 PMX Editor 补上再导入: %s" % miss[:12])

W = collections.defaultdict(float); C = collections.defaultdict(int); M = collections.defaultdict(set)
meshes = [o for o in bpy.data.objects if o.type == 'MESH'
          and any(md.type == 'ARMATURE' and md.object == arm for md in o.modifiers)]
assert meshes, "没有网格的骨骼修改器指向这个骨架"
for o in meshes:
    names = {g.index: g.name for g in o.vertex_groups}
    for v in o.data.vertices:
        for g in v.groups:
            if g.weight > 0.001:
                n = names[g.group]; W[n] += g.weight; C[n] += 1; M[n].add(o.name)
out = []
for b in arm.data.bones:
    pb = arm.pose.bones[b.name]
    out.append(dict(n=b.name, p=b.parent.name if b.parent else None,
                    h=list(mw @ b.head_local), t=list(mw @ b.tail_local), d=b.use_deform,
                    x=list((mw.to_3x3() @ b.matrix_local.to_3x3().col[0]).normalized()),   # 骨的 X 轴(膝盖转轴用)
                    w=round(W.get(b.name, 0), 2), c=C.get(b.name, 0), m=sorted(M.get(b.name, [])),
                    con=[(c.type, getattr(c, 'subtarget', '')) for c in pb.constraints]))
json.dump(out, open(os.path.join(OUT, "mmd_bones.json"), 'w', encoding='utf-8'), ensure_ascii=False)

# 脚后跟: 鞋子网格左右两侧最靠后的 y / 最低的 z
# 没有单独的鞋子网格时, 改用 足首D/足先EX 权重 > 0.5 的顶点
heel = {}
shoe = CFG.get("鞋子网格") or ""
if shoe:
    assert shoe in bpy.data.objects, ("找不到鞋子网格「%s」, 名字不对就改配置, 没有鞋子网格就留空" % shoe)
    o = bpy.data.objects[shoe]; omw = IF @ o.matrix_world
    for s, sg in (('L', 1), ('R', -1)):
        P = [omw @ v.co for v in o.data.vertices if (omw @ v.co).x * sg > 0]
        heel[s] = dict(ymax=max(p.y for p in P), zmin=min(p.z for p in P), n=len(P))
else:
    for s in ('L', 'R'):
        want = {'足首D.' + s, '足先EX.' + s}; P = []
        for o in meshes:
            idx = {g.index for g in o.vertex_groups if g.name in want}; omw = IF @ o.matrix_world
            P += [omw @ v.co for v in o.data.vertices if sum(g.weight for g in v.groups if g.group in idx) > 0.5]
        assert P, ('量不到脚后跟: 没有鞋子网格, 也没有 足首D/足先EX 的权重', s)
        heel[s] = dict(ymax=max(p.y for p in P), zmin=min(p.z for p in P), n=len(P))
json.dump(heel, open(os.path.join(OUT, "heel.json"), 'w'))
json.dump([list(r) for r in FRAME], open(os.path.join(OUT, "frame.json"), 'w'))

vg = set()
for o in meshes: vg |= {g.name for g in o.vertex_groups}
rb = sum(1 for o in bpy.data.objects if getattr(o, 'mmd_type', '') == 'RIGID_BODY')
print('骨架', arm.name, '共', len(arm.data.bones), '根骨, 有权重的', len(W))
if any(abs(FRAME[i][j] - (i == j)) > 1e-5 for i in range(4) for j in range(4)):
    import math
    print('角色在场景里挪过或转过(绕竖轴 %.1f°): 按角色自身朝向搭图纸, 第 3 步再放回原位' % math.degrees(_rot.to_euler().z))
print('网格', len(meshes), '个:', ', '.join(o.name for o in meshes[:8]) + (' …' if len(meshes) > 8 else ''))
print('MMD 刚体', rb, '个' + ('(想保留物理就做第 8 步)' if rb else ''))
odd = sorted(vg - {b.name for b in arm.data.bones})
if odd: print('顶点组里不是骨名的(不会动它们):', odd[:8])
print('下一步: 步骤 = "2"')
