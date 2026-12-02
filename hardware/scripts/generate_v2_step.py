"""
根据实测零件尺寸生成的 v2 定制版二轮平衡车 3D 打印套件 (OpenCASCADE B-Rep STEP + STL)
实测尺寸匹配:
  - 电机: 侧出轴无编码器 TT 电机 20 x 22 x 65 mm, 螺丝孔外缘距 21 mm (中心距 ~18 mm)
  - 轮胎: 65 x 25 mm, 轮胎内侧距电机外壳仅 3~4 mm -> 采用【单内侧加强壁 + 外侧全开放防蹭轮】设计!
  - 拓展板: 46 x 73 mm (左右螺丝孔中心距 ~41~42 mm, 预留可调腰孔)
  - 电池盒: 4 节电池盒 59 x 63 mm (独立顶层托板 + 围框, 抬高重心且前移配平)

输出文件:
  1. balance_car_v2_base.step     (底壳 - 平放打印零支撑)
  2. balance_car_v2_top_deck.step (顶层电池托板 - 平放打印零支撑)
  3. 同步输出高精度 .stl
"""
import os
import gmsh


def add_rounded_rect_plate(occ, x0, x1, y0, y1, z0, h, r):
    parts = [
        occ.addBox(x0 + r, y0, z0, (x1 - x0) - 2 * r, y1 - y0, h),
        occ.addBox(x0, y0 + r, z0, x1 - x0, (y1 - y0) - 2 * r, h),
        occ.addCylinder(x0 + r, y0 + r, z0, 0, 0, h, r),
        occ.addCylinder(x1 - r, y0 + r, z0, 0, 0, h, r),
        occ.addCylinder(x0 + r, y1 - r, z0, 0, 0, h, r),
        occ.addCylinder(x1 - r, y1 - r, z0, 0, 0, h, r),
    ]
    res, _ = occ.fuse([(3, parts[0])], [(3, t) for t in parts[1:]])
    return res[0][1]


def add_stadium_slot_z(occ, x0, x1, cy, z0, h, r):
    """Horizontal stadium slot along X, extruded along Z."""
    b = occ.addBox(x0, cy - r, z0, x1 - x0, 2 * r, h)
    c1 = occ.addCylinder(x0, cy, z0, 0, 0, h, r)
    c2 = occ.addCylinder(x1, cy, z0, 0, 0, h, r)
    res, _ = occ.fuse([(3, b)], [(3, c1), (3, c2)])
    return res[0][1]


def add_stadium_slot_y_z(occ, cx, y0, y1, z0, h, r):
    """Stadium slot along Y, extruded along Z."""
    b = occ.addBox(cx - r, y0, z0, 2 * r, y1 - y0, h)
    c1 = occ.addCylinder(cx, y0, z0, 0, 0, h, r)
    c2 = occ.addCylinder(cx, y1, z0, 0, 0, h, r)
    res, _ = occ.fuse([(3, b)], [(3, c1), (3, c2)])
    return res[0][1]


def add_vertical_oval_x(occ, x0, x_len, cy, z0, z1, r):
    """Vertical oval hole along Z, cut along X."""
    b = occ.addBox(x0, cy - r, z0, x_len, 2 * r, z1 - z0)
    c1 = occ.addCylinder(x0, cy, z0, x_len, 0, 0, r)
    c2 = occ.addCylinder(x0, cy, z1, x_len, 0, 0, r)
    res, _ = occ.fuse([(3, b)], [(3, c1), (3, c2)])
    return res[0][1]


def export_and_verify(out_dir, name, vols):
    # 清除任何不属于单一实体的多余孤立 0D/1D/2D 几何体, 确保 STEP 导出为纯单零件 (.SLDPRT) 而非装配体 (.SLDASM)
    occ = gmsh.model.occ
    occ.synchronize()
    keep = set(vols)
    all_3d = gmsh.model.getEntities(3)
    extra_3d = [e for e in all_3d if e not in keep]
    if extra_3d:
        occ.remove(extra_3d, recursive=True)
        occ.synchronize()
    # 仅保留单一实体的边界子元素, 删除布尔相切产生的孤立线/点
    bnd_2d = set(gmsh.model.getBoundary(list(keep), oriented=False, recursive=False))
    bnd_1d = set(gmsh.model.getBoundary(list(bnd_2d), oriented=False, recursive=False))
    bnd_0d = set(gmsh.model.getBoundary(list(bnd_1d), oriented=False, recursive=False))
    stray = (
        [e for e in gmsh.model.getEntities(2) if e not in bnd_2d]
        + [e for e in gmsh.model.getEntities(1) if e not in bnd_1d]
        + [e for e in gmsh.model.getEntities(0) if e not in bnd_0d]
    )
    if stray:
        occ.remove(stray, recursive=False)
        occ.synchronize()

    step_path = os.path.join(out_dir, f"{name}.step")
    stl_path = os.path.join(out_dir, f"{name}.stl")
    gmsh.write(step_path)

    # 严格校验: 必须是纯单零件 (1个 PRODUCT, 0个装配体, 0个杂散线框), 保证 SolidWorks 直接打开为 .SLDPRT
    txt = open(step_path, encoding="utf-8", errors="ignore").read()
    n_prod = txt.count("PRODUCT(")
    n_asm = txt.count("NEXT_ASSEMBLY_USAGE_OCCURRENCE")
    n_wf = txt.count("WIREFRAME")
    n_brep = txt.count("MANIFOLD_SOLID_BREP")
    assert n_prod == 1 and n_asm == 0 and n_wf == 0 and n_brep == 1, (
        f"{name}.step failed single-part check: prod={n_prod}, asm={n_asm}, wf={n_wf}, brep={n_brep}"
    )

    gmsh.option.setNumber("Mesh.MeshSizeMin", 0.8)
    gmsh.option.setNumber("Mesh.MeshSizeMax", 3.0)
    gmsh.option.setNumber("Mesh.MeshSizeFromCurvature", 18)
    gmsh.model.mesh.generate(2)
    gmsh.write(stl_path)

    gmsh.model.add(f"verify_{name}")
    imported = gmsh.model.occ.importShapes(step_path)
    gmsh.model.occ.synchronize()
    v = [e for e in imported if e[0] == 3]
    bbox = gmsh.model.getBoundingBox(-1, -1)
    vol_mm3 = gmsh.model.occ.getMass(3, v[0][1]) if v else 0.0
    print(f"[{name}] OK SINGLE-PART SLDPRT! STEP={os.path.getsize(step_path)//1024}KB | solids={len(v)} | vol={vol_mm3/1000:.1f}cm3 | "
          f"size=({bbox[3]-bbox[0]:.1f} x {bbox[4]-bbox[1]:.1f} x {bbox[5]-bbox[2]:.1f} mm)")


def build_base(out_dir):
    gmsh.model.add("balance_car_v2_base")
    occ = gmsh.model.occ

    # --- 实测核心参数 (mm) ---
    plate_t = 3.5
    center_half_w = 33.0   # 中间净宽 66mm (轻松容纳 46x73 拓展板 + 4根铜柱)
    inner_wall_t = 3.5     # 加厚单内侧固定壁 (超稳!)
    tt_w = 20.5            # 实测 20mm + 0.5mm 公差
    tt_h = 22.4            # 实测 22mm + 0.4mm 公差
    tt_l = 66.0            # 实测 65mm + 1.0mm 公差
    tt_front_y = 12.5      # 轮轴 Y=0, 齿轮箱前端在 +12.5mm
    tt_back_y = tt_front_y - tt_l  # -53.5mm
    tt_hole_y = -20.0      # TT 电机 M3 固定通孔 Y 位置
    tt_shaft_z = plate_t + tt_h / 2.0  # 14.7mm (配65mm轮离地 32.5 - 14.7 = 17.8mm)
    wall_h = 29.0          # 壁总高 29mm (上孔顶部壁厚 > 3.5mm, 绝不裂!)

    # 外边缘与电机外侧面完全平齐: 33.0 + 3.5 + 20.5 = 57.0 -> 总宽 114mm, 零凸出, 绝对不蹭轮!
    half_w = center_half_w + inner_wall_t + tt_w  # 57.0
    y_back = -57.0
    y_front = 35.0         # 总深 92mm

    # 1. 主底板 (R4 圆角)
    base_tag = add_rounded_rect_plate(occ, -half_w, half_w, y_back, y_front, 0.0, plate_t, 4.0)
    solids = []

    # 2. 左右 TT 电机【单内侧加强固定壁 + 前后限位挡块】(外侧全开放, 彻底杜绝蹭轮!)
    for side in (-1, 1):
        # 内侧壁 X 范围: [33.0, 36.5] (右侧) 或 [-36.5, -33.0] (左侧)
        wx0 = side * center_half_w if side > 0 else -(center_half_w + inner_wall_t)
        solids.append(occ.addBox(wx0, tt_back_y - 2.6, plate_t - 0.5, inner_wall_t, tt_l + 5.2, wall_h - plate_t + 0.5))

        # 电机底座外侧区间 X: [36.5, 57.0]
        mx0 = center_half_w + inner_wall_t if side > 0 else -half_w

        # 前端限位挡板 (挡住齿轮箱前端, 不伸出 X=±57)
        solids.append(occ.addBox(mx0 - (0.5 if side > 0 else 0.0), tt_front_y, plate_t - 0.5, tt_w + 0.5, 2.6, 13.0))

        # 后端限位挡板 (挡住马达屁股, 中间留 10mm 接线槽, 与内侧壁重叠 0.5mm 确保布尔融合无缝)
        cx_m = side * (center_half_w + inner_wall_t + tt_w / 2.0)
        half_stop = (tt_w - 10.0) / 2.0
        solids.append(occ.addBox(mx0 - (0.5 if side > 0 else 0.0), tt_back_y - 2.6, plate_t - 0.5, half_stop + (0.5 if side > 0 else 0.0), 2.6, 11.0))
        solids.append(occ.addBox(cx_m + 5.0, tt_back_y - 2.6, plate_t - 0.5, half_stop + (0.5 if side < 0 else 0.0), 2.6, 11.0))

        # 加强筋 (内侧壁底部加宽小加强肋, 避开拓展板和铜柱)
        rib_x = (center_half_w - 2.0) if side > 0 else -(center_half_w + 0.5)
        solids.append(occ.addBox(rib_x, -36.0, plate_t - 0.5, 2.5, 42.0, 4.5))

    fused, _ = occ.fuse([(3, base_tag)], [(3, s) for s in solids])

    # 3. 开孔与开槽
    cutters = []

    # (a) 内侧壁: 兼容双出轴 U 型缺口 + 两个竖向微调 M3 腰孔 (兼容 17.5~18.5mm 孔距)
    for side in (-1, 1):
        wx_start = (center_half_w - 3.0) if side > 0 else -(center_half_w + inner_wall_t + 1.0)
        cut_len = inner_wall_t + 4.0

        # 轴位 U 槽 (兼容双出轴)
        cutters.append(occ.addCylinder(wx_start, 0.0, tt_shaft_z, cut_len, 0.0, 0.0, 4.8))
        cutters.append(occ.addBox(wx_start, -4.8, tt_shaft_z, cut_len, 9.6, wall_h + 5.0))

        # 上下两个 M3 微调腰孔 (下孔底边留 0.35mm 高于底板顶面, 避免相切面产生杂散边)
        for sz in (-1, 1):
            cz = tt_shaft_z + sz * 8.75
            cutters.append(add_vertical_oval_x(occ, wx_start, cut_len, tt_hole_y, cz - 0.4, cz + 0.4, 1.7))

    # (b) 顶层电池架 4 根 M3 铜柱孔 (避开 46mm 宽的拓展板, 位于 X=±28.5, Y=-44 / +16)
    for sx in (-28.5, 28.5):
        for sy in (-44.0, 16.0):
            cutters.append(occ.addCylinder(sx, sy, -1.0, 0.0, 0.0, plate_t + 2.0, 1.7))

    # (c) 拓展板 (46 x 73mm) 四角可调安装槽
    # 拓展板居中放于 Y=-14 (占 Y:-50.5..+22.5, X:-23..+23)
    # 实测 46mm 宽边孔外缘距 45mm -> 中心距约 40~42mm (X=±20.5); 73mm 长边孔中心距约 66~68mm (Y=-47.5 / +19.5)
    for sx in (-20.5, 20.5):
        for sy in (-47.5, 19.5):
            # 横向微调槽 (X 覆盖 ±18.5..±22.0, 兼容 37~44mm 宽孔距)
            x0, x1 = (sx - 1.5, sx + 1.5)
            cutters.append(add_stadium_slot_z(occ, x0, x1, sy, -1.0, plate_t + 2.0, 1.75))

    # (d) 前端黑线循迹传感器长条调节槽 (Y=29.5mm, 离地 17.8mm 黄金检测高度!)
    cutters.append(add_stadium_slot_z(occ, -34.0, -12.0, 29.5, -1.0, plate_t + 2.0, 1.7))
    cutters.append(add_stadium_slot_z(occ, 12.0, 34.0, 29.5, -1.0, plate_t + 2.0, 1.7))
    # 循迹模块过线槽
    cutters.append(add_stadium_slot_z(occ, -8.0, 8.0, 24.5, -1.0, plate_t + 2.0, 1.8))

    # (e) 中央预留 MPU6050 水平固定孔 (无凸台全平, 不挡拓展板) + 中央过线/减重槽
    for sx in (-7.5, 7.5):
        cutters.append(occ.addCylinder(sx, 0.0, -1.0, 0.0, 0.0, plate_t + 2.0, 1.5))
    cutters.append(add_stadium_slot_z(occ, -11.0, 11.0, -28.0, -1.0, plate_t + 2.0, 2.8))
    cutters.append(add_stadium_slot_z(occ, -11.0, 11.0, -14.0, -1.0, plate_t + 2.0, 2.8))

    final_vols, _ = occ.cut(fused, [(3, c) for c in cutters])
    occ.synchronize()
    export_and_verify(out_dir, "balance_car_v2_base", final_vols)


def build_top_deck(out_dir):
    """
    顶层电池托板: 专门适配 59 x 63 mm 的 4 节电池盒
    安装位置: 用 4 根 M3 铜柱 (建议长 35~45mm) 架在底壳 (X=±28.5, Y=-44 / +16) 上方
    电池中心位于 Y=+4mm (略微前移, 刚好与偏后的两颗 TT 电机配平, 整车重心落在轮轴正上方!)
    """
    gmsh.model.add("balance_car_v2_top_deck")
    occ = gmsh.model.occ

    deck_t = 3.0
    bat_in_x = 60.4   # 实测 59mm + 1.4mm 余量 (电池盒横放 59 沿 X, 63 沿 Y; 也可反放)
    bat_in_y = 64.4   # 实测 63mm + 1.4mm 余量
    bat_cy = 4.0      # 略微前移配平 TT 电机尾部重量
    fence_t = 2.6
    fence_h = 10.0    # 围框高 10mm (从底面算总高 13mm)

    deck_half_w = bat_in_x / 2.0 + fence_t + 3.2  # 36.0 -> 总宽 72mm
    y_back = -49.0
    y_front = bat_cy + bat_in_y / 2.0 + fence_t + 1.0  # 4 + 32.2 + 2.6 + 1.0 = 39.8 -> 总深 88.8mm

    # 1. 托板主体
    plate = add_rounded_rect_plate(occ, -deck_half_w, deck_half_w, y_back, y_front, 0.0, deck_t, 4.0)
    solids = []

    # 2. 电池盒四边定位围框 (中间留出线和扎带缺口)
    bx0, bx1 = -bat_in_x / 2.0, bat_in_x / 2.0
    by0, by1 = bat_cy - bat_in_y / 2.0, bat_cy + bat_in_y / 2.0

    # 左/右围栏 (分段留出中间 16mm 方便塞电池和绑扎带)
    for sx in (-1, 1):
        fx0 = bx1 if sx > 0 else bx0 - fence_t
        solids.append(occ.addBox(fx0, by0 - fence_t, deck_t - 0.5, fence_t, 20.0 + fence_t, fence_h + 0.5))
        solids.append(occ.addBox(fx0, by1 - 20.0, deck_t - 0.5, fence_t, 20.0 + fence_t, fence_h + 0.5))

    # 前/后围栏 (中间留 16mm 电池出线口)
    for sy_pos in (by0 - fence_t, by1):
        solids.append(occ.addBox(bx0, sy_pos, deck_t - 0.5, 22.0, fence_t, fence_h + 0.5))
        solids.append(occ.addBox(bx1 - 22.0, sy_pos, deck_t - 0.5, 22.0, fence_t, fence_h + 0.5))

    fused, _ = occ.fuse([(3, plate)], [(3, s) for s in solids])

    # 3. 开孔
    cutters = []
    # 4 个与底壳对齐的 M3 铜柱孔 + 顶部沉头孔 (让螺丝头完全埋平, 不顶电池盒!)
    for sx in (-28.5, 28.5):
        for sy in (-44.0, 16.0):
            cutters.append(occ.addCylinder(sx, sy, -1.0, 0.0, 0.0, deck_t + 2.0, 1.7))
            cutters.append(occ.addCylinder(sx, sy, deck_t - 1.6, 0.0, 0.0, 4.0, 3.3))

    # 左右魔术贴/扎带穿槽 (把电池盒死死绑在托板上, 摔车不飞!)
    for sx in (-33.0, 33.0):
        cutters.append(add_stadium_slot_y_z(occ, sx, bat_cy - 10.0, bat_cy + 10.0, -1.0, deck_t + 2.0, 1.8))

    # 中央减重 & 走线大圆孔 (省材料 + 电源线直接往下穿到拓展板)
    cutters.append(occ.addCylinder(0.0, bat_cy, -1.0, 0.0, 0.0, deck_t + 2.0, 12.0))
    cutters.append(add_stadium_slot_z(occ, -14.0, 14.0, -37.0, -1.0, deck_t + 2.0, 3.0))

    final_vols, _ = occ.cut(fused, [(3, c) for c in cutters])
    occ.synchronize()
    export_and_verify(out_dir, "balance_car_v2_top_deck", final_vols)


if __name__ == "__main__":
    out_dir = os.path.dirname(os.path.abspath(__file__))
    gmsh.initialize()
    gmsh.option.setNumber("General.Terminal", 0)
    build_base(out_dir)
    build_top_deck(out_dir)
    gmsh.finalize()
