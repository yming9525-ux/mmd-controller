# ============================================================
# 角色绑定 · 生成后自动装配脚本(第 3 步自动填好并挂上, 一般不用手改)
# 注册在 metarig 的 Rigify > Run Script After Generation, 每次 Generate 结束自动执行
#   1. 样条链(裙摆/披风)总控收纳: 总控/起点/末端扭转/末端手柄 -> 「裙摆 (总控)」, 默认隐藏
#   2. 样条链 FK 用和头发一样的骨形, 「裙摆 (FK)」默认隐藏
#   3. 样条控制点统一缩放 0.4
#   4. 手脚 FK 自动跟随 IK(驱动器)
#   5. 眼睛注视(eye_common 总控 + 左右目标点)
#   6. MMD 物理(第 8 步接了才有): 重建 ORG 骨的「MMD物理」约束和驱动器, 碰撞体挂回 DEF 骨
#   7. 样条链双层: 样条控制点跟随最近的 FK 骨, FK 摆完还能拖样条点叠加形变(IK_FK 统一 0)
#   8. MMD 骨跟随(做过 5B 才有): 重建「MMD跟随-」辅助骨, 四肢 IK 拉伸关掉
# ============================================================
import bpy
import re

RIG_NAME = "角色_rig"          # rig 物体名
SPLINE = ["裙摆"]              # 样条链(配置里类型 = 裙摆)的名字前缀
SHAPE_SRC = "前发_01"          # 样条链的 FK 控制器照抄这根骨的形状(第一条头发)
rig = bpy.data.objects.get(RIG_NAME)


def _spl(n, p):
    return not n.startswith(("MCH-", "DEF-", "ORG-")) and (n == p or n.startswith((p + "_", p + ".")))


if rig:
    # ---------- 1. 样条链总控收纳 ----------
    _box = rig.data.collections_all.get("裙摆 (总控)")
    if _box:
        for _b in rig.data.bones:
            _n = _b.name
            for _p in SPLINE:
                if _spl(_n, _p) and ("_master" in _n or _n.startswith((_p + "_start", _p + "_end-twist", _p + "_end0"))):
                    for _c in list(_b.collections):
                        if _c != _box:
                            _c.unassign(_b)
                    _box.assign(_b)
        _box.is_visible = False

    # ---------- 2. 样条链 FK 用和头发一样的骨形 ----------
    # 从头发控制器的 Rigify 骨形复制一份(重新生成时头发骨形会重建, 所以每次照抄)
    _wn = "WGT-" + RIG_NAME + "_FK骨形"
    _src = rig.pose.bones.get(SHAPE_SRC)
    _src = _src.custom_shape if _src else None
    _me = bpy.data.meshes.get(_wn + "_mesh") or bpy.data.meshes.new(_wn + "_mesh")
    if _src:
        _me.clear_geometry()
        _me.from_pydata([v.co[:] for v in _src.data.vertices], [e.vertices[:] for e in _src.data.edges], [])
    _wob = bpy.data.objects.get(_wn)
    if not _wob:
        _wob = bpy.data.objects.new(_wn, _me)
        _wc = bpy.data.collections.get("WGTS_" + RIG_NAME)
        (_wc or bpy.context.scene.collection).objects.link(_wob)
        _wob.hide_viewport = True
        _wob.hide_render = True
    _wob.data = _me
    _sc = rig.data.collections_all.get("裙摆 (FK)")
    if _sc:
        for _b in _sc.bones:
            _pb = rig.pose.bones[_b.name]
            _pb.custom_shape = _wob
            _pb.use_custom_shape_bone_size = True
        _sc.is_visible = False

    # ---------- 3. 样条控制点统一缩放 0.4 ----------
    for _pb in rig.pose.bones:
        _n = _pb.name
        if any(_spl(_n, _p) for _p in SPLINE) and any(k in _n for k in ("_start", "_mid", "_end", "_master")):
            _pb.custom_shape_scale_xyz = (0.4, 0.4, 0.4)

    # ---------- 4. 手脚 FK 自动跟随 IK ----------
    # 配对从 ORG 骨的两个 CopyTransforms 约束里读; influence = 1 - IK_FK
    _n5 = 0
    for _pb in rig.pose.bones:
        if not _pb.name.startswith("ORG-"):
            continue
        _cts = [c for c in _pb.constraints if c.type == "COPY_TRANSFORMS" and c.subtarget]
        if len(_cts) != 2:
            continue
        _fk = next((c.subtarget for c in _cts if "_fk" in c.subtarget), None)
        _ik = next((c.subtarget for c in _cts if "_ik" in c.subtarget), None)
        if not (_fk and _ik):
            continue
        _fkbone = rig.pose.bones.get(_fk)
        if not _fkbone or _ik not in rig.pose.bones:
            continue
        _side = ".L" if _fk.endswith(".L") else (".R" if _fk.endswith(".R") else "")
        _cand = "upper_arm_parent" if any(k in _fk for k in ("arm", "hand")) else "thigh_parent"
        _slider = _cand + _side
        if _slider not in rig.pose.bones or "IK_FK" not in rig.pose.bones[_slider].keys():
            continue
        for _c in [x for x in _fkbone.constraints if x.name == "跟随IK"]:
            _fkbone.constraints.remove(_c)
        _c = _fkbone.constraints.new("COPY_TRANSFORMS")
        _c.name = "跟随IK"
        _c.target = rig
        _c.subtarget = _ik
        _fcu = _c.driver_add("influence")
        _d = _fcu.driver
        _d.type = "SCRIPTED"
        _v = _d.variables.new()
        _v.name = "ikfk"
        _v.type = "SINGLE_PROP"
        _v.targets[0].id = rig
        _v.targets[0].data_path = 'pose.bones["%s"]["IK_FK"]' % _slider
        _d.expression = "1 - ikfk"
        _n5 += 1
    print("[装配] 手脚跟随IK %d 个" % _n5)

    # ---------- 5. 眼睛注视: eye.L/R 阻尼追踪 eye_target.L/R(总控 eye_common 带着两个目标点) ----------
    for _s in ("L", "R"):
        _pb = rig.pose.bones.get("eye." + _s)
        _tg = "eye_target." + _s
        if not _pb or _tg not in rig.pose.bones:
            continue
        for _c in [x for x in _pb.constraints if x.name == "注视"]:
            _pb.constraints.remove(_c)
        _c = _pb.constraints.new("DAMPED_TRACK")
        _c.name = "注视"
        _c.target = rig
        _c.subtarget = _tg
        # 转总控 = 两眼一起转(像 MMD 的 両目): 眼骨和总控都朝正前、Z 朝上, 本地轴一致
        for _c in [x for x in _pb.constraints if x.name == "总控转动"]:
            _pb.constraints.remove(_c)
        if "eye_common" in rig.pose.bones:
            _c = _pb.constraints.new("COPY_ROTATION")
            _c.name = "总控转动"
            _c.target = rig
            _c.subtarget = "eye_common"
            _c.owner_space = _c.target_space = "LOCAL"
            _c.mix_mode = "BEFORE"

    # ---------- 6. MMD 物理: 物理刚体带动 ORG 骨, 静态碰撞体挂在 DEF 骨上 ----------
    # 对照表在文本块「MMD物理映射.json」; rig 物体属性「MMD物理」是总开关(0 = 关, 1 = 开)
    _t = bpy.data.texts.get("MMD物理映射.json")
    if _t:
        import json
        from mathutils import Matrix
        _m = json.loads(_t.as_string())
        if "MMD物理" not in rig:
            rig["MMD物理"] = 1.0
        rig.id_properties_ui("MMD物理").update(min=0.0, max=1.0, soft_min=0.0, soft_max=1.0,
                                              description="MMD 刚体物理影响 (0 = 关)")
        _ad = rig.animation_data or rig.animation_data_create()
        for _bn, _en, _ty in _m["dynamic"]:
            _pb = rig.pose.bones.get(_bn)
            _e = bpy.data.objects.get(_en)
            if not _pb or not _e:
                continue
            for _c in [x for x in _pb.constraints if x.name == "MMD物理"]:
                _pb.constraints.remove(_c)
            _path = 'pose.bones["%s"].constraints["MMD物理"].influence' % _bn
            _old = _ad.drivers.find(_path)
            if _old:
                _ad.drivers.remove(_old)
            _c = _pb.constraints.new(_ty)          # 放在最后, 盖过 FK/IK
            _c.name = "MMD物理"
            _c.target = _e
            _d = _c.driver_add("influence").driver
            _d.type = "AVERAGE"
            _v = _d.variables.new()
            _v.type = "SINGLE_PROP"
            _v.targets[0].id_type = "OBJECT"
            _v.targets[0].id = rig
            _v.targets[0].data_path = '["MMD物理"]'
        _keep = rig.data.pose_position
        rig.data.pose_position = "REST"
        bpy.context.view_layer.update()
        for _on, _bn, _mw in _m["kinematic"]:
            _o = bpy.data.objects.get(_on)
            if not _o or _bn not in rig.data.bones:
                continue
            if _o.parent != rig or _o.parent_type != "BONE" or _o.parent_bone != _bn:
                _o.parent = rig
                _o.parent_type = "BONE"
                _o.parent_bone = _bn
                _o.matrix_world = Matrix([_mw[0:4], _mw[4:8], _mw[8:12], _mw[12:16]])
        rig.data.pose_position = _keep

    # ---------- 7. 样条链双层: FK 带着样条控制点走, 拖样条点再叠加形变 ----------
    # Rigify 的 spline_tentacle 本身 FK 和样条点二选一(IK_FK 0 只认样条点, 1 只认 FK)
    # 做法: IK_FK 统一 0; 每个样条点加子级约束跟位置最近的 FK 骨;
    #   样条点父级 MCH 上的 SWITCH_PARENT 骨架约束冻结(影响 0), 否则移动 root 时裙子走两倍
    #   子级约束的逆矩阵每次生成后按当前骨位重算(写死的话重新生成后静止就变形)
    _n = 0
    for _p in SPLINE:
        _fk_pat = re.compile("^" + re.escape(_p) + r"(_\d{2})?(\.\d{3})?(\.(L|R))?$")
        _fkb = [b for b in rig.data.bones if _fk_pat.match(b.name)]
        if not _fkb:
            continue
        for _pb in rig.pose.bones:
            if _spl(_pb.name, _p) and "_master" in _pb.name and "IK_FK" in _pb.keys():
                _pb["IK_FK"] = 0.0
        _frozen = set()
        for _pb in rig.pose.bones:
            _pn = _pb.name
            if not _spl(_pn, _p):
                continue
            if not ("_mid" in _pn or _pn.startswith((_p + "_end.", _p + "_end0")) or _pn == _p + "_end"):
                continue
            _par = _pb.parent
            if _par and _par.name not in _frozen:
                for _c in _par.constraints:
                    if _c.type == "ARMATURE":
                        _c.influence = 0.0
                _frozen.add(_par.name)
            for _c in [x for x in _pb.constraints if x.name == "跟随FK"]:
                _pb.constraints.remove(_c)
            _h = rig.data.bones[_pn].head_local
            _t = min(_fkb, key=lambda b: (b.tail_local - _h).length).name
            _c = _pb.constraints.new("CHILD_OF")
            _c.name = "跟随FK"
            _c.target = rig
            _c.subtarget = _t
            _c.inverse_matrix = rig.pose.bones[_t].matrix.inverted()
            _n += 1
    print("[装配] 样条点跟随 FK %d 个" % _n)

    rig.show_in_front = True

    # ---------- 8. MMD 骨跟随(5B): 重新生成会清掉辅助骨, 按 MMD 骨架上记的对照表重建 ----------
    import json
    for _a in [o for o in bpy.data.objects if o.type == "ARMATURE" and "Rigify跟随" in o.keys()]:
        _info = json.loads(_a["Rigify跟随"])
        if _info.get("rig") != rig.name:
            continue
        _T = {m: r for m, r in _info["对照"].items() if m in _a.data.bones and r in rig.data.bones}
        _vl = bpy.context.view_layer
        _act = _vl.objects.active
        _hid = rig.hide_get()
        rig.hide_set(False)
        _vl.objects.active = rig
        bpy.ops.object.mode_set(mode="EDIT")
        _eb = rig.data.edit_bones
        _RI = rig.matrix_world.inverted()
        _col = rig.data.collections.get("MMD跟随") or rig.data.collections.new("MMD跟随")
        _col.is_visible = False
        for _m, _r in _T.items():
            _h = _eb.get("MMD跟随-" + _m) or _eb.new("MMD跟随-" + _m)
            _l, _q, _s = (_RI @ _a.matrix_world @ _a.data.bones[_m].matrix_local).decompose()
            _R3 = _q.to_matrix()
            _h.head = _l
            _h.tail = _l + _R3.col[1] * max(_a.data.bones[_m].length * _s.y, 1e-3)
            _h.align_roll(_R3.col[2])
            _h.parent = _eb[_r]
            _h.use_connect = False
            _h.use_deform = False
            _h.inherit_scale = "NONE"
            for _c in list(_h.collections):
                _c.unassign(_h)
            _col.assign(_h)
        bpy.ops.object.mode_set(mode="OBJECT")
        rig.hide_set(_hid)
        _vl.objects.active = _act
        for _pb in rig.pose.bones:
            if "IK_Stretch" in _pb.keys():
                _pb["IK_Stretch"] = 0.0
            if _pb.ik_stretch > 0.0:
                _pb.ik_stretch = 0.0
            if _pb.name.startswith(("MCH-forearm_ik.", "MCH-shin_ik.")):
                from mathutils import Euler as _Eu
                _q = _Eu((0.0873, 0, 0)).to_quaternion()   # 解算起点预弯 5°, 防止伸直卡死
                if _pb.rotation_mode == "QUATERNION":
                    _pb.rotation_quaternion = _q
                else:
                    _pb.rotation_euler = _q.to_euler(_pb.rotation_mode)
        print("[装配] MMD 骨跟随辅助骨 %d 根(%s)" % (len(_T), _a.name))
