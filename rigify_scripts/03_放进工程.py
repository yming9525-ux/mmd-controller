# 第 3 步 · 把第 2 步搭好的 metarig 放进开着的工程, 挂上装配脚本(还不生成)
# 由 00_运行.py 调用. 放好后先看图纸, 满意了再做第 4 步
# 改了链条表重新做第 2 步以后, 再跑这一步会把旧 metarig 换成新的(rig 保留, 第 4 步重新生成)
import bpy, os, json
from mathutils import Matrix

OUT = CFG['工作文件夹']; META = CFG['metarig']; RIG = CFG['rig']
assert os.path.exists(os.path.join(OUT, 'metarig.blend')), '还没做第 2 步(工作文件夹里没有 metarig.blend)'
assert CFG['MMD骨架'] in bpy.data.objects, ('工程里找不到 MMD 骨架「%s」' % CFG['MMD骨架'])
info = json.load(open(os.path.join(OUT, '链条信息.json'), encoding='utf-8'))
备份('放进metarig')

old = bpy.data.objects.get(META)
keep_rig = old.data.rigify_target_rig if old else None
coll = old.users_collection[0] if old else bpy.data.objects[CFG['MMD骨架']].users_collection[0]
if old:
    od = old.data; old.name = META + '_旧'; od.name = META + '_旧'
with bpy.data.libraries.load(os.path.join(OUT, 'metarig.blend'), link=False) as (df, dt):
    dt.objects = [META]
meta = dt.objects[0]
assert meta.name == META, ('放进来的 metarig 名字不对', meta.name)
coll.objects.link(meta)
meta.show_in_front = True
# 图纸是按角色自身坐标搭的, 放回 MMD 角色在场景里的位置和朝向(第 1 步记下的)
fp = os.path.join(OUT, 'frame.json')
meta.parent = None
meta.matrix_world = Matrix(json.load(open(fp))) if os.path.exists(fp) else Matrix.Identity(4)
if old:
    bpy.data.objects.remove(old)
    if od.users == 0: bpy.data.armatures.remove(od)
    if keep_rig: meta.data.rigify_target_rig = keep_rig
    print('已替换旧 metarig, 生成时更新原来的 rig「%s」' % (keep_rig.name if keep_rig else RIG))

# 装配脚本: 用模板, 填上这个角色的 rig 名、样条链前缀、FK 骨形来源
src = open(os.path.join(CFG['脚本夹'], '装配脚本模板.py'), encoding='utf-8').read()
rep = {'RIG_NAME = "角色_rig"': 'RIG_NAME = "%s"' % RIG,
       'SPLINE = ["裙摆"]': 'SPLINE = %s' % json.dumps(info['样条前缀'], ensure_ascii=False),
       'SHAPE_SRC = "前发_01"': 'SHAPE_SRC = "%s"' % info['骨形来源']}
for a, b in rep.items():
    assert src.count(a) == 1, ('装配脚本模板里找不到', a)
    src = src.replace(a, b)
tn = CFG['角色名'] + '装配.py'
txt = bpy.data.texts.get(tn) or bpy.data.texts.new(tn)
txt.clear(); txt.write(src)
assert txt.as_string().strip() == src.strip(), '装配脚本写入后回读不一致'
meta.data.rigify_finalize_script = txt
print('已放进', meta.name, '(%d 根骨, 在集合「%s」)' % (len(meta.data.bones), coll.name))
print('装配脚本: 文本块「%s」, 样条链 %s, FK 骨形照抄 %s' % (tn, info['样条前缀'] or '无', info['骨形来源'] or '无'))
print('现在可以在视图里看看图纸(metarig)的骨头位置; 没问题就 步骤 = "4"')
