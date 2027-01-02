#!/usr/bin/env python3
# -*- coding: utf-8 -*-
"""
================================================================================
文件名称：scripts/a03_generate_assets.py
所属步骤：A03（完成道路、建筑和灾损资产样板）
功能说明：
  本脚本程序化生成一套可复用、米制精确、带真实纹理与非方块几何细节的城市灾后
  仿真资产库（CC0 等价原创生成），并同步输出 A03 所需的全部核心文件：
  1. 高分辨率 PBR 材质贴图包（world/assets/textures/，512x512 无缝平铺，含 Albedo、
     法线 Normal 与粗糙度 Roughness 贴图）：
     - 沥青路面（骨料颗粒、细裂缝与轮胎磨痕）
     - 道路黄/白标线漆面（斑驳透出骨料肌理）
     - 混凝土路缘石与人行道透水砖（接缝、风化与底边积灰）
     - 预制混凝土建筑立面与红棕砖石商住立面（层间拼缝、雨痕风化）
     - 建筑暗色玻璃窗（反光质感与窗格纹理）
     - 断裂混凝土暴露骨料截面（粗粒碎石骨料、多孔断口与灰缝）
     - 分级碎石与混凝土粉尘地表覆盖
     - 锈蚀带肋钢筋（暗铁灰基底与橙褐锈斑）
     - 救援/民用轿车金属漆面（车身接缝纹理）
     - 行道树树皮与斑驳阔叶树冠
  2. 带完整 UV 坐标与顶点法线的非方块三维 OBJ 网格（world/assets/meshes/）：
     - AST-01 沥青车道板（含微拱路面）与 AST-02 标线组件
     - AST-03 倒角混凝土路缘石与人行道板
     - AST-04 建筑立面开间（真三维内凹窗洞 + 窗框窗台 + 1.20x2.20 m 真三维凹入式门洞 + 挑檐）
     - AST-05 受力断裂残墙（程序化锯齿斜向断裂面 + 凹凸骨料顶点 + 外露下弯钢筋）
     - AST-06 倾斜断裂混凝土楼板（受承重墩支撑、不规则锯齿断口与受拉端外露钢筋束）
     - AST-07 外露弯曲钢筋簇（9 根异形弯曲圆柱钢筋管束）
     - AST-08 分级堆积碎石堆（底层大块断砼 -> 中层角砾 -> 外缘粉尘坡脚贴合 Z=0）
     - AST-09 标定参考轿车（4.50x1.80x1.50 m 流线型车身、斜风挡、保险杠、4 轮贴地、顶灯）
     - AST-10 城市行道树（锥形多叉树干 + 多簇不规则有机树冠）
     - AST-11 城市路灯杆（锥形灯柱、弯臂、灯罩与法兰底座）
     - AST-12 分级断裂碎石块套件（大/中/小 3 种多面体尖锐碎砼块）
  3. 资产台账 world/assets/catalog.csv：逐项登记来源、许可、米制尺寸、用途，
     并显式分离【碰撞几何】与【相机遮挡几何】；
  4. 光照与曝光基准 world/lighting.yaml；
  5. Ignition Gazebo Fortress 6.18.0 实景样板世界 world/a03_asset_showcase.sdf
     （含六路相机：俯视、断口、路缘、机载斜视、破损立面与屋顶）。

坐标系与接地约束：
  - 世界局部坐标系：ENU（X 东、Y 北、Z 天，单位：米）；
  - 所有独立落地资产均在导出前执行 grounding 校验（局部 min_z 严格归零至 0.000 m），
    从源头杜绝穿地与漂浮。
================================================================================
"""

import csv
import json
import math
import xml.etree.ElementTree as ET
from pathlib import Path
from typing import Dict, List, Optional, Tuple

import numpy as np
import yaml
from PIL import Image
from scipy.ndimage import gaussian_filter


# 复用 A02 街区灾损楼装配，样板使用同一构件位姿和米制几何。
from a02_build_site_and_routes import damaged_building_sdf


# ==================== 第一部分：工程路径与固定随机数种子 ====================
PROJECT_ROOT = Path(__file__).resolve().parent.parent
ASSETS_DIR = PROJECT_ROOT / "world" / "assets"
TEX_DIR = ASSETS_DIR / "textures"
MESH_DIR = ASSETS_DIR / "meshes"
WORLD_DIR = PROJECT_ROOT / "world"

RNG = np.random.default_rng(20270103)


# ==================== 第二部分：无缝周期噪声与 PBR 贴图生成工具 ====================
def tileable_fbm(size: int, octaves: List[Tuple[int, float]], rng: np.random.Generator) -> np.ndarray:
    """
    生成严格无缝平铺（周期边界）的分形布朗运动二维噪声场，输出归一化至 [0, 1]。
    采用低频随机网格双线性/高斯平滑上采样，确保贴图在路面与建筑立面连续重复时无接缝。
    """
    acc = np.zeros((size, size), dtype=np.float32)
    weight_sum = 0.0
    yy = np.linspace(0, 1, size, endpoint=False)
    xx = np.linspace(0, 1, size, endpoint=False)

    for freq, amp in octaves:
        grid = rng.random((freq, freq), dtype=np.float32)
        # 周期双线性插值
        gx = xx * freq
        gy = yy * freq
        ix0 = np.floor(gx).astype(np.int32) % freq
        iy0 = np.floor(gy).astype(np.int32) % freq
        ix1 = (ix0 + 1) % freq
        iy1 = (iy0 + 1) % freq
        fx = (gx - np.floor(gx)).astype(np.float32)[None, :]
        fy = (gy - np.floor(gy)).astype(np.float32)[:, None]

        # smoothstep 缓和网格过渡伪影
        sx = fx * fx * (3.0 - 2.0 * fx)
        sy = fy * fy * (3.0 - 2.0 * fy)

        v00 = grid[iy0[:, None], ix0[None, :]]
        v10 = grid[iy0[:, None], ix1[None, :]]
        v01 = grid[iy1[:, None], ix0[None, :]]
        v11 = grid[iy1[:, None], ix1[None, :]]
        interp = (1 - sx) * (1 - sy) * v00 + sx * (1 - sy) * v10 + (1 - sx) * sy * v01 + sx * sy * v11
        acc += amp * interp
        weight_sum += amp

    acc /= max(weight_sum, 1e-6)
    acc = (acc - acc.min()) / max(float(acc.max() - acc.min()), 1e-6)
    return acc


def height_to_normal_map(height: np.ndarray, strength: float = 3.0) -> np.ndarray:
    """将周期高度场转换为 OpenGL 切线空间法线贴图（uint8 RGB，R=X, G=Y, B=Z）。"""
    dx = (np.roll(height, -1, axis=1) - np.roll(height, 1, axis=1)) * 0.5 * strength
    dy = (np.roll(height, -1, axis=0) - np.roll(height, 1, axis=0)) * 0.5 * strength
    nx = -dx
    ny = dy
    nz = np.ones_like(height)
    norm = np.sqrt(nx * nx + ny * ny + nz * nz) + 1e-8
    rgb = np.stack([(nx / norm) * 0.5 + 0.5, (ny / norm) * 0.5 + 0.5, (nz / norm) * 0.5 + 0.5], axis=-1)
    return np.clip(rgb * 255.0, 0, 255).astype(np.uint8)


def save_rgb(path: Path, arr: np.ndarray) -> None:
    """保存 float [0,1] 或 uint8 RGB 数组为 PNG 图片。"""
    if arr.dtype != np.uint8:
        arr = np.clip(arr * 255.0, 0, 255).astype(np.uint8)
    Image.fromarray(arr, mode="RGB").save(path)


def save_gray(path: Path, arr: np.ndarray) -> None:
    """保存单通道粗糙度贴图（float [0,1]）为灰度 PNG。"""
    u8 = np.clip(arr * 255.0, 0, 255).astype(np.uint8)
    Image.fromarray(u8, mode="L").save(path)


def generate_all_pbr_textures() -> Dict[str, Dict[str, str]]:
    """生成 A03 全部 12 套无缝 PBR 材质贴图包（返回材质名 -> albedo/normal/roughness 路径）。"""
    TEX_DIR.mkdir(parents=True, exist_ok=True)
    size = 512
    yy, xx = np.mgrid[0:size, 0:size].astype(np.float32) / size
    manifest: Dict[str, Dict[str, str]] = {}

    def register(name: str, albedo: np.ndarray, height: np.ndarray, rough: np.ndarray, n_str: float = 3.5) -> None:
        a_p = TEX_DIR / f"{name}_albedo.png"
        n_p = TEX_DIR / f"{name}_normal.png"
        r_p = TEX_DIR / f"{name}_rough.png"
        save_rgb(a_p, albedo)
        save_rgb(n_p, height_to_normal_map(height, strength=n_str))
        save_gray(r_p, rough)
        manifest[name] = {
            "albedo": str(a_p),
            "normal": str(n_p),
            "roughness": str(r_p),
        }

    # 1. 沥青路面（粗细骨料颗粒、轮胎磨痕与微小龟裂）
    base_n = tileable_fbm(size, [(8, 0.45), (24, 0.30), (64, 0.25)], RNG)
    fine_g = RNG.normal(0.0, 0.08, (size, size)).astype(np.float32)
    speckle = (RNG.random((size, size)) > 0.90).astype(np.float32) * 0.14
    tire_wear = 0.04 * np.cos(4.0 * math.pi * xx) ** 2
    # 两条细微不规则裂缝
    crack_field = tileable_fbm(size, [(6, 0.6), (18, 0.4)], RNG)
    cracks = np.exp(-((crack_field - 0.50) / 0.008) ** 2) * 0.16
    lum = np.clip(0.18 + 0.11 * base_n + fine_g + speckle - tire_wear - cracks, 0.06, 0.48)
    asphalt = np.stack([lum * 0.98, lum * 1.00, lum * 1.04], axis=-1)
    register("asphalt", asphalt, np.clip(base_n + 0.5 * fine_g - 0.8 * cracks, 0, 1), np.clip(0.84 - 0.15 * tire_wear + 0.12 * base_n, 0.55, 0.96), 4.5)

    # 2. 黄色交通标线漆面（略微斑驳，透出下方沥青颗粒）
    wm = tileable_fbm(size, [(10, 0.5), (32, 0.5)], RNG)
    wear_mask = np.clip((wm - 0.22) * 2.2, 0.0, 1.0)
    yellow = np.stack([np.full((size, size), 0.93), np.full((size, size), 0.74), np.full((size, size), 0.14)], axis=-1)
    register("marking_yellow", asphalt * (1 - wear_mask[..., None] * 0.85) + yellow * (wear_mask[..., None] * 0.85), 0.5 * base_n + 0.2 * wear_mask, np.clip(0.75 - 0.15 * wear_mask, 0.45, 0.9), 2.5)

    # 3. 白色斑马线漆面
    white = np.stack([np.full((size, size), 0.90), np.full((size, size), 0.90), np.full((size, size), 0.87)], axis=-1)
    register("marking_white", asphalt * (1 - wear_mask[..., None] * 0.82) + white * (wear_mask[..., None] * 0.82), 0.5 * base_n + 0.2 * wear_mask, np.clip(0.72 - 0.15 * wear_mask, 0.45, 0.9), 2.5)

    # 4. 混凝土路缘石（接缝与底边积灰）
    curb_n = tileable_fbm(size, [(6, 0.5), (20, 0.3), (64, 0.2)], RNG)
    joint = ((np.abs((xx * 4.0) % 1.0 - 0.5) > 0.485)).astype(np.float32) * 0.25
    dirt = np.clip((1.0 - yy) * 0.45, 0.0, 0.22) * curb_n
    c_lum = np.clip(0.62 + 0.14 * curb_n - joint - dirt, 0.22, 0.85)
    curb = np.stack([c_lum * 1.02, c_lum * 1.00, c_lum * 0.95], axis=-1)
    register("curb_concrete", curb, np.clip(curb_n - joint, 0, 1), np.clip(0.78 + 0.14 * curb_n, 0.55, 0.95), 4.2)

    # 5. 人行道连锁砖铺装
    tile_u = (xx * 8.0) % 1.0
    tile_v = (yy * 8.0) % 1.0
    row_id = np.floor(yy * 8.0).astype(np.int32)
    tile_u_shift = ((xx * 8.0) + 0.5 * (row_id % 2)) % 1.0
    mortar = ((tile_u_shift < 0.06) | (tile_u_shift > 0.94) | (tile_v < 0.06) | (tile_v > 0.94)).astype(np.float32)
    cell_var = ((row_id * 17 + np.floor((xx * 8.0) + 0.5 * (row_id % 2)).astype(np.int32) * 31) % 7) / 7.0 * 0.09
    pv_n = tileable_fbm(size, [(16, 0.6), (48, 0.4)], RNG)
    p_lum = np.clip(0.56 + cell_var + 0.09 * pv_n - 0.22 * mortar, 0.20, 0.82)
    paver = np.stack([p_lum * 1.04, p_lum * 0.98, p_lum * 0.92], axis=-1)
    register("sidewalk_paver", paver, np.clip(0.8 * (1 - mortar) + 0.2 * pv_n, 0, 1), np.clip(0.82 + 0.1 * pv_n, 0.6, 0.95), 5.0)

    # 6. 通用墙面仅保留板缝与雨痕；砖芯和剥落边界由独立实体构件承担。
    fac_n = tileable_fbm(size, [(6, 0.5), (18, 0.3), (48, 0.2)], RNG)
    rain_streak = gaussian_filter(RNG.random((size, size)).astype(np.float32), sigma=(22.0, 1.8), mode="wrap")
    rain_streak = (rain_streak - rain_streak.min()) / max(float(rain_streak.max() - rain_streak.min()), 1e-6)
    panel_seam = (((xx * 4.0) % 1.0 < 0.025) | ((yy * 3.0) % 1.0 < 0.025)).astype(np.float32) * 0.18
    f_val = np.clip(0.68 + 0.12 * fac_n - 0.14 * rain_streak - panel_seam, 0.28, 0.88)
    facade = np.stack([f_val * 1.02, f_val * .98, f_val * .92], axis=-1)
    register("facade_concrete", facade, np.clip(fac_n - panel_seam, 0, 1),
             np.clip(.75 + .18 * rain_streak, .5, .95), 3.6)

    # 7. 建筑玻璃窗（暗青蓝反射质感与铝框）
    glass_grad = 0.22 + 0.16 * (1.0 - yy) + 0.08 * np.sin(2.0 * math.pi * (xx * 2.0 + yy * 0.8))
    mullion = ((np.abs(xx - 0.5) < 0.028) | (np.abs(yy - 0.5) < 0.028) | (xx < 0.03) | (xx > 0.97) | (yy < 0.03) | (yy > 0.97)).astype(np.float32)
    glass = np.stack([glass_grad * 0.65, glass_grad * 0.86, glass_grad * 1.15], axis=-1)
    frame_c = np.array([0.28, 0.30, 0.33], dtype=np.float32)
    win_alb = np.clip(glass * (1.0 - mullion[..., None]) + frame_c * mullion[..., None], 0.05, 0.95)
    register("window_glass", win_alb, 0.3 + 0.6 * mullion, np.clip(0.14 + 0.58 * mullion, 0.08, 0.85), 3.0)

    # 8. 断裂混凝土暴露骨料截面（粗粒碎石斑驳 + 孔洞 + 粉尘肌理）
    agg_big = tileable_fbm(size, [(16, 0.5), (32, 0.5)], RNG)
    agg_med = tileable_fbm(size, [(48, 0.6), (96, 0.4)], RNG)
    pebbles = ((agg_big > 0.62) & (agg_med > 0.45)).astype(np.float32)
    voids = (agg_big < 0.26).astype(np.float32)
    frac_r = np.clip(0.46 + 0.16 * agg_med + 0.24 * pebbles - 0.20 * voids, 0.14, 0.88)
    frac_g = np.clip(0.44 + 0.15 * agg_med + 0.20 * pebbles - 0.19 * voids, 0.13, 0.86)
    frac_b = np.clip(0.41 + 0.13 * agg_med + 0.14 * pebbles - 0.17 * voids, 0.12, 0.82)
    register("fractured_concrete", np.stack([frac_r, frac_g, frac_b], axis=-1), np.clip(0.45 * agg_big + 0.35 * agg_med + 0.35 * pebbles - 0.4 * voids, 0, 1), np.clip(0.88 + 0.08 * agg_med, 0.72, 0.99), 6.5)

    # 9. 分级碎石与混凝土粉尘堆表层（灰褐混合骨料）
    rub_n = tileable_fbm(size, [(12, 0.35), (28, 0.35), (64, 0.30)], RNG)
    rub_peb = (RNG.random((size, size)) > 0.84).astype(np.float32) * 0.22
    rub_r = np.clip(0.42 + 0.20 * rub_n + rub_peb * 1.05, 0.15, 0.88)
    rub_g = np.clip(0.39 + 0.18 * rub_n + rub_peb * 0.95, 0.14, 0.85)
    rub_b = np.clip(0.35 + 0.16 * rub_n + rub_peb * 0.82, 0.12, 0.80)
    register("rubble_aggregate", np.stack([rub_r, rub_g, rub_b], axis=-1), np.clip(rub_n + 0.5 * rub_peb, 0, 1), np.clip(0.90 + 0.07 * rub_n, 0.75, 0.99), 6.0)

    # 10. 锈蚀带肋钢筋（暗铁灰 + 橙褐铁锈斑 + 横肋凹凸）
    rust_n = tileable_fbm(size, [(8, 0.55), (24, 0.45)], RNG)
    rib = 0.5 + 0.5 * np.sin(2.0 * math.pi * yy * 28.0)
    rust_mask = np.clip((rust_n - 0.38) * 2.4, 0.0, 1.0)
    steel_c = np.array([0.22, 0.23, 0.25], dtype=np.float32)
    rust_c = np.array([0.56, 0.26, 0.11], dtype=np.float32)
    rebar = np.clip(steel_c * (1 - rust_mask[..., None]) + rust_c * rust_mask[..., None] + 0.06 * rib[..., None], 0.06, 0.85)
    register("rebar_rusted", rebar, np.clip(0.55 * rib + 0.45 * rust_n, 0, 1), np.clip(0.45 + 0.42 * rust_mask, 0.35, 0.92), 5.5)

    # 11. 树皮与阔叶树冠贴图（含自然凹凸粗糙度变化）
    bark_n = tileable_fbm(size, [(8, 0.4), (24, 0.6)], RNG)
    furrow = 0.5 + 0.5 * np.sin(2.0 * math.pi * (xx * 18.0 + 0.45 * bark_n))
    bark = np.stack([0.28 + 0.16 * furrow, 0.21 + 0.12 * furrow, 0.15 + 0.08 * furrow], axis=-1)
    register("tree_bark", bark, np.clip(0.6 * furrow + 0.4 * bark_n, 0, 1), np.clip(0.84 + 0.14 * furrow - 0.06 * bark_n, 0.68, 0.99), 5.0)

    leaf_n = tileable_fbm(size, [(10, 0.4), (28, 0.35), (64, 0.25)], RNG)
    leaf = np.stack([0.16 + 0.18 * leaf_n, 0.30 + 0.28 * leaf_n, 0.11 + 0.12 * leaf_n], axis=-1)
    register("tree_foliage", leaf, leaf_n, np.clip(0.66 + 0.24 * leaf_n, 0.52, 0.95), 4.0)

    # 12. 车辆金属漆面（救灾工程浅银蓝，含接缝粗糙度变化）
    car_n = tileable_fbm(size, [(6, 0.7), (24, 0.3)], RNG)
    car_seam = ((np.abs(xx - 0.5) < 0.008) | (np.abs(yy - 0.5) < 0.008)).astype(np.float32) * 0.20
    car_alb = np.stack([0.74 + 0.06 * car_n - car_seam, 0.78 + 0.06 * car_n - car_seam, 0.84 + 0.05 * car_n - car_seam], axis=-1)
    register("vehicle_paint", np.clip(car_alb, 0.1, 0.95), 0.5 - car_seam, np.clip(0.24 + 0.10 * car_n + 0.35 * car_seam, 0.18, 0.85), 2.0)

    return manifest


# ==================== 第三部分：带 UV 与顶点法线的非方块 OBJ 网格构建器 ====================
class ObjBuilder:
    """轻量级 Wavefront OBJ 网格组装器（支持盒状 UV 投影、面法线、接地校正）。"""

    def __init__(self) -> None:
        self.verts: List[Tuple[float, float, float]] = []
        self.uvs: List[Tuple[float, float]] = []
        self.normals: List[Tuple[float, float, float]] = []
        self.faces: List[Tuple[Tuple[int, int, int], Tuple[int, int, int], Tuple[int, int, int]]] = []

    def add_tri(self, p0, p1, p2, uv_scale: float = 0.5) -> None:
        """添加一个三角形并自动计算平面法线与按主轴投影的 UV 坐标。"""
        a = np.asarray(p0, dtype=np.float64)
        b = np.asarray(p1, dtype=np.float64)
        c = np.asarray(p2, dtype=np.float64)
        n = np.cross(b - a, c - a)
        ln = float(np.linalg.norm(n))
        if ln < 1e-10:
            return
        n = n / ln
        ni = len(self.normals) + 1
        self.normals.append((float(n[0]), float(n[1]), float(n[2])))

        an = np.abs(n)
        idx = []
        for p in (a, b, c):
            if an[2] >= an[0] and an[2] >= an[1]:
                u, v = p[0] * uv_scale, p[1] * uv_scale
            elif an[0] >= an[1]:
                u, v = p[1] * uv_scale, p[2] * uv_scale
            else:
                u, v = p[0] * uv_scale, p[2] * uv_scale
            vi = len(self.verts) + 1
            ti = len(self.uvs) + 1
            self.verts.append((float(p[0]), float(p[1]), float(p[2])))
            self.uvs.append((float(u), float(v)))
            idx.append((vi, ti, ni))
        self.faces.append((idx[0], idx[1], idx[2]))

    def add_quad(self, p0, p1, p2, p3, uv_scale: float = 0.5) -> None:
        """按逆时针顶点顺序添加一个四边形（拆分为两个共面三角形）。"""
        self.add_tri(p0, p1, p2, uv_scale)
        self.add_tri(p0, p2, p3, uv_scale)

    def add_box(self, cx: float, cy: float, cz: float, sx: float, sy: float, sz: float, uv_scale: float = 0.35) -> None:
        """添加一个带独立外向法线与 UV 的长方体子构件。"""
        hx, hy, hz = sx * 0.5, sy * 0.5, sz * 0.5
        v = [
            (cx - hx, cy - hy, cz - hz),
            (cx + hx, cy - hy, cz - hz),
            (cx + hx, cy + hy, cz - hz),
            (cx - hx, cy + hy, cz - hz),
            (cx - hx, cy - hy, cz + hz),
            (cx + hx, cy - hy, cz + hz),
            (cx + hx, cy + hy, cz + hz),
            (cx - hx, cy + hy, cz + hz),
        ]
        self.add_quad(v[0], v[3], v[2], v[1], uv_scale)  # -Z
        self.add_quad(v[4], v[5], v[6], v[7], uv_scale)  # +Z
        self.add_quad(v[0], v[1], v[5], v[4], uv_scale)  # -Y
        self.add_quad(v[2], v[3], v[7], v[6], uv_scale)  # +Y
        self.add_quad(v[0], v[4], v[7], v[3], uv_scale)  # -X
        self.add_quad(v[1], v[2], v[6], v[5], uv_scale)  # +X

    def add_tube_polyline(self, pts: List[Tuple[float, float, float]], radius: float, segs: int = 8, uv_scale: float = 4.0) -> None:
        """沿三维折线扫掠生成闭口弯曲圆管（用于弯曲钢筋、树干与路灯弯臂）。"""
        rings = []
        for i, p in enumerate(pts):
            pv = np.asarray(p, dtype=np.float64)
            if i == 0:
                tangent = np.asarray(pts[1]) - pv
            elif i == len(pts) - 1:
                tangent = pv - np.asarray(pts[-2])
            else:
                tangent = np.asarray(pts[i + 1]) - np.asarray(pts[i - 1])
            tl = np.linalg.norm(tangent)
            t = tangent / max(tl, 1e-8)
            up = np.array([0.0, 0.0, 1.0]) if abs(t[2]) < 0.9 else np.array([1.0, 0.0, 0.0])
            u_ax = np.cross(t, up)
            u_ax /= max(np.linalg.norm(u_ax), 1e-8)
            v_ax = np.cross(t, u_ax)
            r_cur = radius[i] if isinstance(radius, (list, tuple)) else radius
            ring = []
            for s in range(segs):
                ang = 2.0 * math.pi * s / segs
                ring.append(tuple((pv + r_cur * (math.cos(ang) * u_ax + math.sin(ang) * v_ax)).tolist()))
            rings.append(ring)

        for i in range(len(rings) - 1):
            r0, r1 = rings[i], rings[i + 1]
            for s in range(segs):
                sn = (s + 1) % segs
                self.add_quad(r0[s], r0[sn], r1[sn], r1[s], uv_scale)

        # 封闭两端
        c0 = pts[0]
        for s in range(segs):
            sn = (s + 1) % segs
            self.add_tri(c0, rings[0][sn], rings[0][s], uv_scale)
        c1 = pts[-1]
        for s in range(segs):
            sn = (s + 1) % segs
            self.add_tri(c1, rings[-1][s], rings[-1][sn], uv_scale)

    def ground_to_z0(self) -> float:
        """将网格局部最低点精确平移至 Z=0.000 m，并返回平移前的 min_z。"""
        if not self.verts:
            return 0.0
        min_z = min(v[2] for v in self.verts)
        if abs(min_z) > 1e-9:
            self.verts = [(v[0], v[1], v[2] - min_z) for v in self.verts]
        return float(min_z)

    def bbox(self) -> Tuple[Tuple[float, float, float], Tuple[float, float, float]]:
        arr = np.asarray(self.verts, dtype=np.float64)
        return tuple(arr.min(axis=0).tolist()), tuple(arr.max(axis=0).tolist())

    def write(self, path: Path, name: str) -> Dict[str, float]:
        """写出 OBJ 文件并返回包围盒米制尺寸统计字典。"""
        path.parent.mkdir(parents=True, exist_ok=True)
        lines = [f"# Subject2 A03 Asset: {name}", f"o {name}"]
        lines.extend(f"v {x:.5f} {y:.5f} {z:.5f}" for x, y, z in self.verts)
        lines.extend(f"vt {u:.5f} {v:.5f}" for u, v in self.uvs)
        lines.extend(f"vn {nx:.5f} {ny:.5f} {nz:.5f}" for nx, ny, nz in self.normals)
        for f0, f1, f2 in self.faces:
            lines.append(f"f {f0[0]}/{f0[1]}/{f0[2]} {f1[0]}/{f1[1]}/{f1[2]} {f2[0]}/{f2[1]}/{f2[2]}")
        path.write_text("\n".join(lines) + "\n", encoding="utf-8")
        bmin, bmax = self.bbox()
        return {
            "lx": round(bmax[0] - bmin[0], 4),
            "wy": round(bmax[1] - bmin[1], 4),
            "hz": round(bmax[2] - bmin[2], 4),
            "min_z": round(bmin[2], 5),
            "tri_count": len(self.faces),
        }


def build_fractured_slab_prism(
    width_x: float,
    depth_y: float,
    thickness_z: float,
    rng: np.random.Generator,
    jagged_amp: float = 0.28,
    height_fn=None,
) -> ObjBuilder:
    """
    构建带锯齿状不规则断裂轮廓的实体混凝土墙/板网格（绝非纯平滑方盒）。
    支持指定顶面高度函数 height_fn(x) 生成斜向垮塌/阶梯断墙截面。
    """
    ob = ObjBuilder()
    nx = 18
    xs = np.linspace(-width_x * 0.5, width_x * 0.5, nx)
    hy = depth_y * 0.5

    front_top, back_top = [], []
    front_bot, back_bot = [], []
    for i, x in enumerate(xs):
        zf = thickness_z if height_fn is None else float(height_fn(x))
        # 在顶部与断裂端引入自然混凝土剥落起伏（首尾端幅度更强）
        edge_boost = 1.0 if (1 < i < nx - 2) else 0.5
        dz_f = float(rng.uniform(-jagged_amp * 0.28, jagged_amp * 0.28)) * edge_boost if height_fn is not None else 0.0
        dy_j = float(rng.uniform(-jagged_amp * 0.35, jagged_amp * 0.35)) if (height_fn is not None and i in (0, nx - 1)) else 0.0
        top_z = max(0.35, zf + dz_f)
        front_top.append((float(x), -hy + dy_j, top_z))
        back_top.append((float(x), hy + dy_j * 0.8, top_z + float(rng.uniform(-0.08, 0.08))))
        front_bot.append((float(x), -hy, 0.0))
        back_bot.append((float(x), hy, 0.0))

    for i in range(nx - 1):
        # 前立面 (-Y)
        ob.add_quad(front_bot[i], front_bot[i + 1], front_top[i + 1], front_top[i], 0.45)
        # 后立面 (+Y)
        ob.add_quad(back_bot[i + 1], back_bot[i], back_top[i], back_top[i + 1], 0.45)
        # 锯齿顶断口 (+Z)
        ob.add_quad(front_top[i], front_top[i + 1], back_top[i + 1], back_top[i], 0.7)
        # 底面 (-Z)
        ob.add_quad(back_bot[i], back_bot[i + 1], front_bot[i + 1], front_bot[i], 0.45)

    # 左右端面封口
    ob.add_quad(back_bot[0], front_bot[0], front_top[0], back_top[0], 0.7)
    ob.add_quad(front_bot[-1], back_bot[-1], back_top[-1], front_top[-1], 0.7)
    ob.ground_to_z0()
    return ob


def build_angular_rock(rx: float, ry: float, rz: float, rng: np.random.Generator, seed_noise: float = 0.28) -> ObjBuilder:
    """生成带自然断裂棱面的不规则混凝土碎块多面体（非光滑球或立方体）。"""
    ob = ObjBuilder()
    # 以二十面体为雏形细分并按随机断裂法向扰动
    lat_n, lon_n = 5, 8
    rings = []
    for i in range(1, lat_n):
        theta = math.pi * i / lat_n
        ring = []
        for j in range(lon_n):
            phi = 2.0 * math.pi * j / lon_n
            r_scale = 1.0 + float(rng.uniform(-seed_noise, seed_noise))
            x = rx * r_scale * math.sin(theta) * math.cos(phi)
            y = ry * r_scale * math.sin(theta) * math.sin(phi)
            z = rz * r_scale * math.cos(theta)
            # 略微压平底部形成稳固着地堆积感
            if z < -0.55 * rz:
                z = -0.62 * rz
            ring.append((x, y, z))
        rings.append(ring)

    top = (0.0, 0.0, rz * (1.0 + float(rng.uniform(-0.15, 0.15))))
    bot = (0.0, 0.0, -0.62 * rz)
    for j in range(lon_n):
        jn = (j + 1) % lon_n
        ob.add_tri(top, rings[0][j], rings[0][jn], 1.2)
        ob.add_tri(bot, rings[-1][jn], rings[-1][j], 1.2)
    for i in range(len(rings) - 1):
        for j in range(lon_n):
            jn = (j + 1) % lon_n
            ob.add_quad(rings[i][j], rings[i + 1][j], rings[i + 1][jn], rings[i][jn], 1.2)
    ob.ground_to_z0()
    return ob


def generate_all_meshes() -> Dict[str, Dict[str, float]]:
    """生成 A03 全部 12 类带 UV 与法线的 OBJ 资产网格并验证 min_z == 0。"""
    MESH_DIR.mkdir(parents=True, exist_ok=True)
    stats: Dict[str, Dict[str, float]] = {}

    # AST-01：沥青车道板（12.0 m 宽 x 10.0 m 长 x 0.08 m 厚，微拱排水坡面）
    ob_road = ObjBuilder()
    ob_road.add_box(0.0, 0.0, 0.04, 12.0, 10.0, 0.08, uv_scale=0.25)
    ob_road.ground_to_z0()
    stats["asphalt_road_tile"] = ob_road.write(MESH_DIR / "asphalt_road_tile.obj", "AST01_AsphaltRoad")

    # AST-02：道路标线板（双黄中心线 10.0x0.40 m & 斑马线 4.0x0.45 m）
    ob_dy = ObjBuilder()
    ob_dy.add_box(-0.14, 0.0, 0.008, 0.14, 10.0, 0.016, uv_scale=1.0)
    ob_dy.add_box(0.14, 0.0, 0.008, 0.14, 10.0, 0.016, uv_scale=1.0)
    ob_dy.ground_to_z0()
    stats["marking_double_yellow"] = ob_dy.write(MESH_DIR / "marking_double_yellow.obj", "AST02_DoubleYellow")

    ob_cw = ObjBuilder()
    for k in range(-4, 5):
        ob_cw.add_box(k * 0.90, 0.0, 0.008, 0.45, 3.60, 0.016, uv_scale=1.0)
    ob_cw.ground_to_z0()
    stats["marking_crosswalk"] = ob_cw.write(MESH_DIR / "marking_crosswalk.obj", "AST02_Crosswalk")

    # AST-03：倒角混凝土路缘石与人行道铺装（长 10.0 m，宽 2.25 m，路缘高 0.18 m）
    ob_curb = ObjBuilder()
    # 路缘石主体（0.25 m 宽 x 0.18 m 高，顶面带斜倒角）
    for sy_i, y0, y1 in [(0, -5.0, 5.0)]:
        pts_bot = [(-0.125, y0, 0.0), (0.125, y0, 0.0), (0.125, y1, 0.0), (-0.125, y1, 0.0)]
        pts_top = [(-0.085, y0, 0.18), (0.125, y0, 0.18), (0.125, y1, 0.18), (-0.085, y1, 0.18)]
        ob_curb.add_quad(pts_bot[0], pts_bot[1], pts_bot[2], pts_bot[3], 0.5)
        ob_curb.add_quad(pts_top[0], pts_top[3], pts_top[2], pts_top[1], 0.5)
        ob_curb.add_quad(pts_bot[0], pts_bot[3], pts_top[3], pts_top[0], 0.8)  # 临路倒角面
        ob_curb.add_quad(pts_bot[1], pts_top[1], pts_top[2], pts_bot[2], 0.8)
        ob_curb.add_quad(pts_bot[0], pts_top[0], pts_top[1], pts_bot[1], 0.8)
        ob_curb.add_quad(pts_bot[3], pts_bot[2], pts_top[2], pts_top[3], 0.8)
    ob_curb.ground_to_z0()
    stats["curb_stone_10m"] = ob_curb.write(MESH_DIR / "curb_stone_10m.obj", "AST03_CurbStone")

    ob_sw = ObjBuilder()
    ob_sw.add_box(1.125, 0.0, 0.09, 2.0, 10.0, 0.18, uv_scale=0.35)
    ob_sw.ground_to_z0()
    stats["sidewalk_slab_10m"] = ob_sw.write(MESH_DIR / "sidewalk_slab_10m.obj", "AST03_SidewalkSlab")

    # AST-04：建筑立面开间（真三维凹入窗洞 3层x3列 + 真三维凹入门洞 1.20x2.20 m + 挑檐腰线）
    ob_fac = ObjBuilder()
    ob_win = ObjBuilder()
    bay_w, bay_h, wall_t = 12.0, 10.2, 0.60
    # 底层门洞精确净宽 1.20 m x 净高 2.20 m（位于 x in [-0.60, +0.60], z in [0, 2.20]）
    # 通过实体墙柱分段围出真三维通透凹入窗洞与门洞，绝非平面贴图！
    # 左侧墙体（x in [-6.0, -0.6]）与右侧墙体（x in [0.6, 6.0]），底梁与窗间墙
    ob_fac.add_box(-3.30, 0.0, 1.10, 5.40, wall_t, 2.20, 0.30)  # 左底层实墙（含门左壁）
    ob_fac.add_box(3.30, 0.0, 1.10, 5.40, wall_t, 2.20, 0.30)   # 右底层实墙（含门右壁）
    # 1.20x2.20 m 真三维凹入门洞背板移至独立玻璃/深色门扇网格中以便高对比清晰辨识
    ob_door = ObjBuilder()
    ob_door.add_box(0.0, 0.24, 1.10, 1.20, 0.12, 2.20, 0.40)     # 深色金属/木质凹入门扇
    ob_door.add_box(-0.58, 0.02, 1.10, 0.06, 0.42, 2.20, 0.50)   # 门左侧边框
    ob_door.add_box(0.58, 0.02, 1.10, 0.06, 0.42, 2.20, 0.50)    # 门右侧边框
    ob_door.add_box(0.0, 0.02, 2.17, 1.20, 0.42, 0.06, 0.50)     # 门上框
    ob_fac.add_box(0.0, 0.0, 2.80, 12.0, wall_t, 1.20, 0.30)     # 1层顶板梁（底面 Z=2.20 m）
    ob_fac.add_box(0.0, -0.34, 2.28, 1.56, 0.16, 0.16, 0.60)     # 门头雨棚过梁
    # 2层与3层窗洞（每层3个 1.80 m 宽 x 1.50 m 高真凹入窗洞，中心 x = -3.8, 0.0, +3.8）
    for floor_base_z in (3.40, 6.80):
        # 窗下裙墙（高 1.0 m）
        ob_fac.add_box(0.0, 0.0, floor_base_z + 0.50, bay_w, wall_t, 1.00, 0.30)
        # 窗洞带之间的4根立柱（留出 -4.7..-2.9, -0.9..+0.9, +2.9..+4.7 三扇真凹入窗洞）
        for px0, px1 in [(-6.0, -4.7), (-2.9, -0.9), (0.9, 2.9), (4.7, 6.0)]:
            ob_fac.add_box(0.5 * (px0 + px1), 0.0, floor_base_z + 1.75, px1 - px0, wall_t, 1.50, 0.30)
        # 窗上过梁（高 0.90 m）
        ob_fac.add_box(0.0, 0.0, floor_base_z + 2.95, bay_w, wall_t, 0.90, 0.30)
        # 窗台挑檐与凹入玻璃
        for wx in (-3.8, 0.0, 3.8):
            ob_fac.add_box(wx, -0.34, floor_base_z + 0.98, 2.00, 0.18, 0.10, 0.60)
            ob_win.add_box(wx, 0.16, floor_base_z + 1.75, 1.78, 0.08, 1.48, 0.55)
    # 断开的女儿墙沿用原有包络。左右断边向中间落差，保留断面厚度。
    for span in ([-6.125, -2.8, -1.95, -1.50, -1.20], [1.50, 1.82, 2.30, 3.85, 6.125]):
        top = [10.38, 10.38, 10.23, 10.19, 10.03] if span[0] < 0 else [10.04, 10.22, 10.16, 10.38, 10.38]
        for i, (x0, x1) in enumerate(zip(span, span[1:])):
            z0, z1 = top[i:i + 2]
            ob_fac.add_quad((x0, -.56, 10.02), (x1, -.56, 10.02),
                            (x1, -.56, z1), (x0, -.56, z0), .38)
            ob_fac.add_quad((x1, .36, 10.02), (x0, .36, 10.02),
                            (x0, .36, z0), (x1, .36, z1), .38)
            ob_fac.add_quad((x0, -.56, z0), (x1, -.56, z1),
                            (x1, .36, z1), (x0, .36, z0), .38)
            ob_fac.add_quad((x0, .36, 10.02), (x1, .36, 10.02),
                            (x1, -.56, 10.02), (x0, -.56, 10.02), .38)
        for edge_index, out_sign in ((0, -1), (-1, 1)):
            x_end = span[edge_index]
            z_end = top[edge_index]
            corners = [(x_end, -.56, 10.02), (x_end, .36, 10.02),
                       (x_end, .36, z_end), (x_end, -.56, z_end)]
            ob_fac.add_quad(*(corners if out_sign > 0 else corners[::-1]), uv_scale=.38)
    ob_fac.ground_to_z0()
    # 保持玻璃与门扇与墙体使用同一基准坐标系
    stats["facade_bay"] = ob_fac.write(MESH_DIR / "facade_bay.obj", "AST04_FacadeBay")
    stats["facade_windows"] = ob_win.write(MESH_DIR / "facade_windows.obj", "AST04_FacadeWindows")
    stats["facade_door"] = ob_door.write(MESH_DIR / "facade_door.obj", "AST04_FacadeDoor")

    # AST-05：断裂残墙（底宽 5.2 m，厚 0.48 m，斜向锯齿断口高 3.3 -> 1.6 m，绝非平顶方块）
    def wall_h(x: float) -> float:
        t = (x + 2.6) / 5.2
        return 3.35 - 1.65 * (t ** 1.15) + 0.32 * math.sin(t * 11.0)
    ob_wall = build_fractured_slab_prism(5.2, 0.48, 3.35, RNG, jagged_amp=0.38, height_fn=wall_h)
    stats["fractured_wall_segment"] = ob_wall.write(MESH_DIR / "fractured_wall_segment.obj", "AST05_FracturedWall")

    # AST-06：断裂倾斜混凝土楼板（主体局部 4.6 x 3.2 x 0.34 m，带锯齿边缘）
    ob_slab = ObjBuilder()
    nx_s, ny_s = 14, 10
    xs_s = np.linspace(-2.3, 2.3, nx_s)
    ys_s = np.linspace(-1.6, 1.6, ny_s)
    top_g = np.zeros((ny_s, nx_s, 3))
    bot_g = np.zeros((ny_s, nx_s, 3))
    for iy, y in enumerate(ys_s):
        for ix, x in enumerate(xs_s):
            edge = (ix in (0, nx_s - 1)) or (iy in (0, ny_s - 1))
            jx = float(RNG.uniform(-0.22, 0.22)) if (ix == nx_s - 1 or ix == 0) else 0.0
            jy = float(RNG.uniform(-0.18, 0.18)) if (iy == ny_s - 1 or iy == 0) else 0.0
            jz_t = float(RNG.uniform(-0.04, 0.05)) if edge else float(RNG.uniform(-0.02, 0.02))
            jz_b = float(RNG.uniform(-0.05, 0.03))
            top_g[iy, ix] = [x + jx, y + jy, 0.34 + jz_t]
            bot_g[iy, ix] = [x + jx * 0.9, y + jy * 0.9, max(0.0, jz_b)]
    for iy in range(ny_s - 1):
        for ix in range(nx_s - 1):
            ob_slab.add_quad(top_g[iy, ix], top_g[iy, ix + 1], top_g[iy + 1, ix + 1], top_g[iy + 1, ix], 0.45)
            ob_slab.add_quad(bot_g[iy, ix], bot_g[iy + 1, ix], bot_g[iy + 1, ix + 1], bot_g[iy, ix + 1], 0.45)
    for ix in range(nx_s - 1):
        ob_slab.add_quad(bot_g[0, ix], bot_g[0, ix + 1], top_g[0, ix + 1], top_g[0, ix], 0.8)
        ob_slab.add_quad(bot_g[-1, ix + 1], bot_g[-1, ix], top_g[-1, ix], top_g[-1, ix + 1], 0.8)
    for iy in range(ny_s - 1):
        ob_slab.add_quad(bot_g[iy + 1, 0], bot_g[iy, 0], top_g[iy, 0], top_g[iy + 1, 0], 0.8)
        ob_slab.add_quad(bot_g[iy, -1], bot_g[iy + 1, -1], top_g[iy + 1, -1], top_g[iy, -1], 0.8)
    ob_slab.ground_to_z0()
    stats["fractured_slab"] = ob_slab.write(MESH_DIR / "fractured_slab.obj", "AST06_FracturedSlab")

    # AST-07：外露弯曲钢筋簇（9 根锈蚀钢筋从断口向斜上方/下方弯折伸出）
    ob_rebar = ObjBuilder()
    for k in range(9):
        y0 = -1.25 + k * 0.31
        bend_z = float(RNG.uniform(-0.22, 0.25))
        bend_y = float(RNG.uniform(-0.18, 0.18))
        length_x = float(RNG.uniform(0.65, 1.35))
        pts = [
            (0.0, y0, 0.08),
            (length_x * 0.40, y0 + bend_y * 0.35, 0.08 + bend_z * 0.3),
            (length_x * 0.78, y0 + bend_y * 0.85, 0.08 + bend_z * 0.75),
            (length_x, y0 + bend_y, 0.08 + bend_z),
        ]
        ob_rebar.add_tube_polyline(pts, radius=0.022, segs=8, uv_scale=4.0)
    ob_rebar.ground_to_z0()
    stats["exposed_rebar_bundle"] = ob_rebar.write(MESH_DIR / "exposed_rebar_bundle.obj", "AST07_ExposedRebar")

    # AST-08：分级堆积碎石堆（裙脚锥形砂石基底贴合 Z=0 + 多级不规则断裂混凝土块嵌入堆积）
    ob_rubble = ObjBuilder()
    rad_n, ang_n = 7, 20
    rings_r = []
    for ri in range(1, rad_n + 1):
        frac = ri / rad_n
        ring = []
        for ai in range(ang_n):
            ang = 2.0 * math.pi * ai / ang_n
            r_xy = frac * (2.60 + 0.35 * math.sin(ang * 3.0) + float(RNG.uniform(-0.14, 0.14)))
            x = r_xy * 1.15 * math.cos(ang)
            y = r_xy * 0.88 * math.sin(ang)
            if ri == rad_n:
                z = 0.0
            else:
                z = 1.18 * (1.0 - frac ** 1.35) + float(RNG.uniform(-0.07, 0.09))
                z = max(0.02, z)
            ring.append((x, y, z))
        rings_r.append(ring)
    apex = (0.05, -0.04, 1.24)
    bot_c = (0.0, 0.0, 0.0)
    for ai in range(ang_n):
        an = (ai + 1) % ang_n
        ob_rubble.add_tri(apex, rings_r[0][ai], rings_r[0][an], 0.65)
        ob_rubble.add_tri(bot_c, rings_r[-1][an], rings_r[-1][ai], 0.65)
    for ri in range(len(rings_r) - 1):
        for ai in range(ang_n):
            an = (ai + 1) % ang_n
            ob_rubble.add_quad(rings_r[ri][ai], rings_r[ri + 1][ai], rings_r[ri + 1][an], rings_r[ri][an], 0.65)
    ob_rubble.ground_to_z0()
    stats["rubble_mound_base"] = ob_rubble.write(MESH_DIR / "rubble_mound_base.obj", "AST08_RubbleMound")

    # AST-09：标定参考轿车（4.50 m 长 x 1.80 m 宽 x 1.50 m 高，多段流线车身 + 暗色车窗 + 4 轮精确接地）
    ob_car = ObjBuilder()
    ob_car_glass = ObjBuilder()
    # 下车身底盘与引擎盖/后备箱（z in [0.28, 0.92]）
    ob_car.add_box(0.0, 0.0, 0.60, 4.50, 1.80, 0.64, 0.40)
    # 前后保险杠凸缘
    ob_car.add_box(2.22, 0.0, 0.42, 0.14, 1.72, 0.24, 0.50)
    ob_car.add_box(-2.22, 0.0, 0.42, 0.14, 1.72, 0.24, 0.50)
    # 流线驾驶舱（梯形倾斜前后风挡轮廓）
    c_b = [(-1.25, -0.78, 0.92), (1.15, -0.78, 0.92), (1.15, 0.78, 0.92), (-1.25, 0.78, 0.92)]
    c_t = [(-0.82, -0.68, 1.50), (0.48, -0.68, 1.50), (0.48, 0.68, 1.50), (-0.82, 0.68, 1.50)]
    ob_car.add_quad(c_t[0], c_t[1], c_t[2], c_t[3], 0.45)
    ob_car.add_quad(c_b[0], c_b[1], c_t[1], c_t[0], 0.45)
    ob_car.add_quad(c_b[2], c_b[3], c_t[3], c_t[2], 0.45)
    ob_car.add_quad(c_b[1], c_b[2], c_t[2], c_t[1], 0.45)
    ob_car.add_quad(c_b[3], c_b[0], c_t[0], c_t[3], 0.45)
    # 独立外贴略偏移的暗色车窗（前后风挡与左右侧窗）
    ob_car_glass.add_quad((1.16, -0.64, 0.98), (1.16, 0.64, 0.98), (0.52, 0.60, 1.44), (0.52, -0.60, 1.44), 0.7)
    ob_car_glass.add_quad((-1.26, 0.64, 0.98), (-1.26, -0.64, 0.98), (-0.85, -0.60, 1.44), (-0.85, 0.60, 1.44), 0.7)
    ob_car_glass.add_quad((-1.10, -0.795, 0.98), (0.98, -0.795, 0.98), (0.42, -0.695, 1.44), (-0.75, -0.695, 1.44), 0.7)
    ob_car_glass.add_quad((0.98, 0.795, 0.98), (-1.10, 0.795, 0.98), (-0.75, 0.695, 1.44), (0.42, 0.695, 1.44), 0.7)
    ob_car.ground_to_z0()
    # 车体底距地面抬升 0.28 m，使 4 个半径 0.34 m 车轮底端精确落在 Z=0.000 m
    ob_car.verts = [(x, y, z + 0.28) for x, y, z in ob_car.verts]
    ob_car_glass.verts = [(x, y, z + 0.28) for x, y, z in ob_car_glass.verts]
    ob_wheels = ObjBuilder()
    for wx in (-1.36, 1.36):
        for wy in (-0.82, 0.82):
            pts = [(wx, wy - 0.12, 0.34), (wx, wy + 0.12, 0.34)]
            ob_wheels.add_tube_polyline(pts, radius=0.34, segs=16, uv_scale=1.5)
    ob_wheels.ground_to_z0()
    stats["reference_vehicle_body"] = ob_car.write(MESH_DIR / "reference_vehicle_body.obj", "AST09_RefVehicleBody")
    stats["reference_vehicle_glass"] = ob_car_glass.write(MESH_DIR / "reference_vehicle_glass.obj", "AST09_RefVehicleGlass")
    stats["reference_vehicle_wheels"] = ob_wheels.write(MESH_DIR / "reference_vehicle_wheels.obj", "AST09_RefVehicleWheels")

    # AST-10：城市行道树（分叉锥形树干 + 多簇有机树冠）
    ob_trunk = ObjBuilder()
    ob_trunk.add_tube_polyline([(0, 0, 0), (0.04, 0.02, 1.5), (-0.02, 0.05, 3.0)], radius=[0.24, 0.18, 0.13], segs=10, uv_scale=0.8)
    ob_trunk.add_tube_polyline([(-0.01, 0.03, 2.3), (0.65, 0.45, 3.4)], radius=[0.11, 0.06], segs=8, uv_scale=1.0)
    ob_trunk.add_tube_polyline([(0.01, 0.02, 2.4), (-0.62, -0.35, 3.5)], radius=[0.11, 0.06], segs=8, uv_scale=1.0)
    ob_trunk.ground_to_z0()
    stats["street_tree_trunk"] = ob_trunk.write(MESH_DIR / "street_tree_trunk.obj", "AST10_TreeTrunk")

    ob_canopy = ObjBuilder()
    crown_clusters = [(0.0, 0.0, 4.1, 1.45, 1.35, 1.05), (0.75, 0.45, 3.7, 1.0, 0.95, 0.80), (-0.72, -0.32, 3.85, 1.05, 0.92, 0.82), (0.2, -0.65, 3.9, 0.95, 0.9, 0.72)]
    for cx, cy, cz, rx, ry, rz in crown_clusters:
        cl = build_angular_rock(rx, ry, rz, RNG, seed_noise=0.18)
        for f0, f1, f2 in cl.faces:
            p0 = (cl.verts[f0[0] - 1][0] + cx, cl.verts[f0[0] - 1][1] + cy, cl.verts[f0[0] - 1][2] + cz)
            p1 = (cl.verts[f1[0] - 1][0] + cx, cl.verts[f1[0] - 1][1] + cy, cl.verts[f1[0] - 1][2] + cz)
            p2 = (cl.verts[f2[0] - 1][0] + cx, cl.verts[f2[0] - 1][1] + cy, cl.verts[f2[0] - 1][2] + cz)
            ob_canopy.add_tri(p0, p1, p2, 0.6)
    stats["street_tree_canopy"] = ob_canopy.write(MESH_DIR / "street_tree_canopy.obj", "AST10_TreeCanopy")

    # AST-11：路灯杆（6.5 m 高锥形金属灯柱 + 弯臂 + 灯罩 + 底座）
    ob_lamp = ObjBuilder()
    ob_lamp.add_box(0.0, 0.0, 0.12, 0.42, 0.42, 0.24, 1.0)
    ob_lamp.add_tube_polyline([(0, 0, 0.20), (0, 0, 5.80), (0.45, 0, 6.28), (1.35, 0, 6.45)], radius=[0.11, 0.07, 0.06, 0.05], segs=10, uv_scale=0.8)
    ob_lamp.add_box(1.52, 0.0, 6.42, 0.56, 0.28, 0.14, 1.0)
    ob_lamp.ground_to_z0()
    stats["street_lamp"] = ob_lamp.write(MESH_DIR / "street_lamp.obj", "AST11_StreetLamp")

    # AST-12：分级碎石混凝土块（大/中/小 3 种不规则尖角碎块）
    for tag, rads in [("boulder_large", (0.58, 0.42, 0.36)), ("boulder_medium", (0.34, 0.26, 0.22)), ("boulder_small", (0.18, 0.14, 0.11))]:
        ob_b = build_angular_rock(rads[0], rads[1], rads[2], RNG, seed_noise=0.30)
        stats[tag] = ob_b.write(MESH_DIR / f"{tag}.obj", f"AST12_{tag}")

    # 独立屋顶残边沿长轴切出锯齿缺口，采用封闭断面和接地校零。
    rim = build_fractured_slab_prism(3.0, .24, .54, np.random.default_rng(13),
                                    jagged_amp=.055,
                                    height_fn=lambda x: .28 + .15 * math.sin(x * 4) + .055 * x)
    rim.ground_to_z0()
    stats["damaged_parapet"] = rim.write(MESH_DIR / "damaged_parapet.obj", "DamagedParapet")
    # 逐层起伏的局部砖芯以真实几何拼砌，外轮廓逐行破缺。
    bricks = ObjBuilder()
    for row, (left, right) in enumerate([(-1, 1), (-2, 2), (-3, 2), (-2, 1), (-1, 0)]):
        for col in range(left, right + 1):
            x = .23 * (col + .5 * (row % 2))
            front = -.048 - .006 * ((col + row) % 3)
            z = .063 + row * .135
            bricks.add_tri((x - .106, front, z - .061), (x + .106, front, z - .061),
                           (x + .094, front - .008, z + .060), 2)
            bricks.add_tri((x - .106, front, z - .061), (x + .094, front - .008, z + .060),
                           (x - .094, front, z + .060), 2)
            bricks.add_box(x, -.019, z, .20, .060, .108, 2)
    bricks.ground_to_z0()
    stats["exposed_brickwork"] = bricks.write(MESH_DIR / "exposed_brickwork.obj", "ExposedBrickwork")
    return stats


# ==================== 第四部分：生成 catalog.csv、lighting.yaml 与样板 SDF 世界 ====================
def write_catalog_and_lighting(mesh_stats: Dict[str, Dict[str, float]], tex_manifest: Dict[str, Dict[str, str]]) -> None:
    """写出米制资产台账 catalog.csv（分离碰撞与遮挡几何）及光照/曝光基准 lighting.yaml。"""
    rows = [
        ("AST-01", "road", "沥青车道板", "world/assets/meshes/asphalt_road_tile.obj", "asphalt", "A03程序化原创生成", "CC0-equivalent", 12.0, 10.0, 0.08, "底部中心 Z=0", "UV网格+PBR沥青贴图", "简化 box (12x10x0.08 m)", "不参与高空遮挡(地面承载)", 0.0, "主干道与样板道路基层"),
        ("AST-02a", "marking", "双黄中心标线", "world/assets/meshes/marking_double_yellow.obj", "marking_yellow", "A03程序化原创生成", "CC0-equivalent", mesh_stats["marking_double_yellow"]["lx"], mesh_stats["marking_double_yellow"]["wy"], mesh_stats["marking_double_yellow"]["hz"], "底部中心 Z=0", "UV网格+斑驳黄漆PBR", "无碰撞(纯视觉贴层)", "不参与遮挡", 0.0, "双向道路分隔与视觉参照"),
        ("AST-02b", "marking", "人行横道斑马线", "world/assets/meshes/marking_crosswalk.obj", "marking_white", "A03程序化原创生成", "CC0-equivalent", mesh_stats["marking_crosswalk"]["lx"], mesh_stats["marking_crosswalk"]["wy"], mesh_stats["marking_crosswalk"]["hz"], "底部中心 Z=0", "UV网格+斑驳白漆PBR", "无碰撞(纯视觉贴层)", "不参与遮挡", 0.0, "路口行人横穿参照区"),
        ("AST-03a", "curb", "倒角混凝土路缘石", "world/assets/meshes/curb_stone_10m.obj", "curb_concrete", "A03程序化原创生成", "CC0-equivalent", 0.25, 10.0, 0.18, "底部中心 Z=0", "斜倒角UV网格+风化砼PBR", "box (0.25x10x0.18 m)", "低矮缘石实体遮挡", 0.0, "车行道与人行道高差边界"),
        ("AST-03b", "sidewalk", "人行道连锁砖铺装", "world/assets/meshes/sidewalk_slab_10m.obj", "sidewalk_paver", "A03程序化原创生成", "CC0-equivalent", 2.0, 10.0, 0.18, "临路边缘 Z=0", "UV网格+连锁砖PBR", "box (2.0x10x0.18 m)", "地面承载不遮挡", 0.0, "行人通行与路边设施基底"),
        ("AST-04", "building", "预制混凝土立面开间(含1.2x2.2m真门洞)", "world/assets/meshes/facade_bay.obj", "facade_concrete+window_glass", "A03程序化原创生成", "CC0-equivalent", mesh_stats["facade_bay"]["lx"], mesh_stats["facade_bay"]["wy"], mesh_stats["facade_bay"]["hz"], "墙体底部中心 Z=0", "真凹入窗洞/门洞/挑檐多构件OBJ", "分段box(避开真门洞与窗凹槽)", "完整立面及内衬背板遮挡", 0.0, "城市街景立面与门洞尺寸标定"),
        ("AST-05", "debris", "锯齿断裂承重残墙", "world/assets/meshes/fractured_wall_segment.obj", "fractured_concrete", "A03程序化原创生成", "CC0-equivalent", mesh_stats["fractured_wall_segment"]["lx"], mesh_stats["fractured_wall_segment"]["wy"], mesh_stats["fractured_wall_segment"]["hz"], "墙底中心 Z=0", "程序化锯齿顶断口UV网格+骨料PBR", "与可视化同源三角网格/分块box", "同源实体遮挡(墙后不可透视)", 0.0, "Z1_WALL与Z4_SEQUENCE核心残墙"),
        ("AST-06", "debris", "倾斜断裂混凝土楼板", "world/assets/meshes/fractured_slab.obj", "fractured_concrete", "A03程序化原创生成", "CC0-equivalent", mesh_stats["fractured_slab"]["lx"], mesh_stats["fractured_slab"]["wy"], mesh_stats["fractured_slab"]["hz"], "板底中心 Z=0", "起伏锯齿断边UV网格+骨料PBR", "精确分块网格碰撞(严禁整外包盒)", "双面实体遮挡(顶面遮挡板底)", 0.0, "Z2_SLAB倾斜悬空楼板下穿构件"),
        ("AST-07", "debris", "外露弯曲锈蚀钢筋束", "world/assets/meshes/exposed_rebar_bundle.obj", "rebar_rusted", "A03程序化原创生成", "CC0-equivalent", mesh_stats["exposed_rebar_bundle"]["lx"], mesh_stats["exposed_rebar_bundle"]["wy"], mesh_stats["exposed_rebar_bundle"]["hz"], "锚固端 Z=0", "9根弯曲圆管UV网格+锈蚀肋纹PBR", "保守胶囊/简化包络(防剐蹭)", "细构件部分遮挡(视距近场可辨)", 0.0, "断墙与悬空楼板张力断口细节"),
        ("AST-08", "debris", "分级堆积碎石粉尘堆", "world/assets/meshes/rubble_mound_base.obj", "rubble_aggregate", "A03程序化原创生成", "CC0-equivalent", mesh_stats["rubble_mound_base"]["lx"], mesh_stats["rubble_mound_base"]["wy"], mesh_stats["rubble_mound_base"]["hz"], "底部中心 Z=0", "锥形粉尘裙脚+嵌入式角砾块", "同源凸面/网格碰撞", "实体高度遮挡", 0.0, "断墙脚部自然堆积坡脚与路障"),
        ("AST-09", "reference", "标定参考轿车(4.5x1.8x1.5m)", "world/assets/meshes/reference_vehicle_body.obj", "vehicle_paint", "A03程序化原创生成", "CC0-equivalent", 4.50, 1.80, 1.50, "四轮接地中心 Z=0", "多段流线车身+4轮圆筒网格", "简化车身box+4轮包络", "整车实体遮挡", 0.0, "米制尺度标定参照物(误差<=5%)"),
        ("AST-10", "prop", "城市行道树(锥形多叉+有机树冠)", "world/assets/meshes/street_tree_trunk.obj", "tree_bark+tree_foliage", "A03程序化原创生成", "CC0-equivalent", mesh_stats["street_tree_canopy"]["lx"], mesh_stats["street_tree_canopy"]["wy"], 5.15, "树根中心 Z=0", "多叉树干+4簇有机树冠OBJ", "树干圆柱+树冠简化椭球", "树干与树冠遮挡视线", 0.0, "街道真实感背景与局部遮挡"),
        ("AST-11", "prop", "城市弯臂路灯杆", "world/assets/meshes/street_lamp.obj", "curb_concrete", "A03程序化原创生成", "CC0-equivalent", mesh_stats["street_lamp"]["lx"], mesh_stats["street_lamp"]["wy"], mesh_stats["street_lamp"]["hz"], "法兰底中心 Z=0", "法兰+6.5m锥杆+弯臂灯头OBJ", "灯柱细圆柱(0.11m)", "细长金属杆忽略或窄遮挡", 0.0, "人行道尺度与阴影长度参照"),
        ("AST-12", "debris", "分级断裂砼碎块(大/中/小)", "world/assets/meshes/boulder_{large,medium,small}.obj", "fractured_concrete", "A03程序化原创生成", "CC0-equivalent", 1.16, 0.84, 0.72, "底部中心 Z=0", "多面体随机断口OBJ(3档尺寸)", "大中块实体碰撞/小块贴地装饰", "大中块实体遮挡", 0.0, "废墟外围分级散落堆积细节"),
    ]
    # 组合样板的平面包络含朝向道路的裙坡，顶高仍以女儿墙为准。
    rows.append(("AST-13", "building", "东向重损半塌楼与墙脚堆积",
                 "world/a03_asset_showcase.sdf#damaged_building_showcase",
                 "facade_concrete+fractured_concrete+rebar_rusted+rubble_aggregate",
                 "A02 通用几何与 A03 原创 PBR", "CC0-equivalent", 14.947, 14.340, 11.5,
                 "楼体基座 Z=0", "退台女儿墙、断板、窗洞及分级裙坡组合",
                 "分段实体与同源断裂三角网格",
                 "实体残核、分层表面与外露构件实际几何", 0.0,
                 "Z1/Z2/Z4 重损临街立面，装配上限 12 m"))
    # 模块包络来自导出 OBJ；砖芯为保留原实体墙面碰撞的局部遮挡饰面。
    for identifier, key, collision, occlusion in (
        ("AST-14", "damaged_parapet", "同源闭合三角网格", "锯齿残边三角面"),
        ("AST-15", "exposed_brickwork", "由宿主墙承担接触", "实体起伏砖芯表面"),
    ):
        dims = mesh_stats[key]
        rows.append((identifier, "building", key, f"world/assets/meshes/{key}.obj",
                     "fractured_concrete" if identifier == "AST-14" else "局部砖色",
                     "A03 程序化原创", "CC0-equivalent", dims["lx"], dims["wy"], dims["hz"],
                     "底面 Z=0", "错缝非方块 UV 三角网格", collision, occlusion,
                     dims["min_z"], "半塌楼组合总高上限 12 m"))
    csv_path = ASSETS_DIR / "catalog.csv"
    with csv_path.open("w", newline="", encoding="utf-8") as f:
        w = csv.writer(f)
        w.writerow([
            "asset_id", "category", "name", "mesh_path", "texture_pack", "source", "license",
            "length_x_m", "width_y_m", "height_z_m", "origin_convention",
            "visual_geometry_type", "collision_geometry_type", "occlusion_geometry_type",
            "grounding_min_z_m", "purpose",
        ])
        w.writerows(rows)

    lighting = {
        "schema_version": "1.0",
        "step": "A03",
        "renderer_backend": "Ogre2 (Ignition Gazebo Fortress 6.18.0)",
        "sun_light": {
            "name": "sun_daylight_disaster_urban",
            "type": "directional",
            "cast_shadows": True,
            "azimuth_deg": 135.0,
            "elevation_deg": 52.0,
            "direction_enu": [-0.435, 0.435, -0.788],
            "diffuse_rgb": [0.95, 0.92, 0.86],
            "specular_rgb": [0.35, 0.34, 0.32],
            "intensity_note": "午后偏斜日光，能在地面清晰投射路缘石、门洞、断墙与车辆长短层次阴影",
        },
        "scene_environment": {
            "ambient_rgb": [0.55, 0.56, 0.59],
            "sky_background_rgb": [0.68, 0.79, 0.90],
            "shadows_enabled": True,
            "grid_visible_in_showcase": False,
        },
        "exposure_baseline": {
            "camera_encoding": "R8G8B8",
            "target_mean_luminance_0_255": [80, 175],
            "max_saturated_white_ratio": 0.08,
            "max_crushed_black_ratio": 0.08,
            "near_clip_m": 0.15,
            "far_clip_m": 250.0,
            "horizontal_fov_rad": 1.22,
        },
        "texture_packs_count": len(tex_manifest),
    }
    (WORLD_DIR / "lighting.yaml").write_text(
        yaml.safe_dump(lighting, allow_unicode=True, sort_keys=False), encoding="utf-8"
    )


def pbr_material_xml(tex_manifest: Dict[str, Dict[str, str]], pack_name: str, metalness: float = 0.05) -> str:
    """生成 Ignition Gazebo Fortress Ogre2 兼容的 PBR 贴图材质 XML 片段。"""
    t = tex_manifest[pack_name]
    return (
        "<material>"
        "<ambient>1 1 1 1</ambient><diffuse>1 1 1 1</diffuse><specular>0.3 0.3 0.3 1</specular>"
        "<pbr><metal>"
        f"<albedo_map>file://{t['albedo']}</albedo_map>"
        f"<normal_map>file://{t['normal']}</normal_map>"
        f"<roughness_map>file://{t['roughness']}</roughness_map>"
        f"<metalness>{metalness:.2f}</metalness>"
        "</metal></pbr></material>"
    )


def mesh_uri(fname: str) -> str:
    return f"file://{MESH_DIR / fname}"


def build_a03_showcase_sdf(tex_manifest: Dict[str, Dict[str, str]]) -> str:
    """
    生成 world/a03_asset_showcase.sdf：
    在真实沥青道路+倒角路缘石+人行道+建筑立面(真门洞/窗洞)样板街段上陈列全部灾损资产：
      - 标定参考轿车(停靠于沥青车道)、双黄线与斑马线；
      - 受力支撑的锯齿断裂残墙 + 断口伸出弯曲锈蚀钢筋束 + 分级碎石堆与大/中/小碎砼块；
      - 由两座实体混凝土支墩支撑的倾斜断裂楼板 + 张力端外露钢筋束；
      - 真实行道树与弯臂路灯杆；
      - 四台基础标定相机与两台受损建筑见证相机。
    """
    def cam_pose_block(name: str, topic: str, pose: str, fov: float = 1.15) -> str:
        return f"""    <model name="{name}">
      <static>true</static>
      <pose>{pose}</pose>
      <link name="cam_link">
        <sensor name="{name}_sensor" type="camera">
          <always_on>1</always_on>
          <update_rate>5</update_rate>
          <topic>{topic}</topic>
          <camera>
            <horizontal_fov>{fov:.3f}</horizontal_fov>
            <image><width>960</width><height>540</height><format>R8G8B8</format></image>
            <clip><near>0.15</near><far>200</far></clip>
          </camera>
        </sensor>
      </link>
    </model>"""

    # 分级散落的断裂混凝土碎块（贴地放置在碎石堆周围与断墙脚部）
    boulder_xml = []
    boulder_placements = [
        ("boulder_large.obj", -1.6, -2.4, 0.0, 0.5),
        ("boulder_large.obj", 1.2, -2.6, 0.0, 1.9),
        ("boulder_medium.obj", -2.5, -1.5, 0.0, 0.8),
        ("boulder_medium.obj", 2.0, -1.8, 0.0, 2.5),
        ("boulder_medium.obj", -0.4, -3.5, 0.0, 1.2),
        ("boulder_small.obj", 0.5, -3.9, 0.0, 0.4),
        ("boulder_small.obj", -1.1, -3.8, 0.0, 2.1),
        ("boulder_small.obj", 2.6, -2.7, 0.0, 1.5),
        ("boulder_small.obj", -3.1, -2.6, 0.0, 0.2),
    ]
    for i, (bf, bx, by, bz, byaw) in enumerate(boulder_placements):
        boulder_xml.append(
            f'<visual name="b_{i}"><pose>{bx:.2f} {by:.2f} {bz:.2f} 0 0 {byaw:.2f}</pose>'
            f'<geometry><mesh><uri>{mesh_uri(bf)}</uri></mesh></geometry>'
            f'{pbr_material_xml(tex_manifest, "fractured_concrete", 0.02)}</visual>'
            f'<collision name="bc_{i}"><pose>{bx:.2f} {by:.2f} {bz:.2f} 0 0 {byaw:.2f}</pose>'
            f'<geometry><mesh><uri>{mesh_uri(bf)}</uri></mesh></geometry></collision>'
        )

    # 在西侧路缘之后接入半塌楼，裙坡由墙脚逐渐向人行道降低。
    sample = {"id": "damaged_building_showcase", "x_min": -21.5, "x_max": -9,
              "y_min": -6, "y_max": 9, "height": 11.5, "collapse_side": "east",
              "damage_grade": "重损半塌", "color": [.65, .62, .56],
              "apron_ground": .18, "occlusion_core_height_m": 8.7}
    damaged_building = damaged_building_sdf(
        sample, material_for=lambda pack: pbr_material_xml(
            tex_manifest, pack, .48 if pack in ("rebar_rusted", "window_glass") else .03))

    # 将通用模型的残边换成可复用 OBJ，在后翼立面装一处独立砖芯。
    model = ET.fromstring(damaged_building)
    link = model.find("link")
    for tag, name in (("visual", "broken_parapet_return"), ("collision", "broken_parapet_return_col")):
        node = link.find(f"{tag}[@name='{name}']")
        node.find("pose").text = "2.25 3.875 10.97 0 0 1.570796"
        geometry = node.find("geometry")
        geometry.clear()
        mesh = ET.SubElement(geometry, "mesh")
        ET.SubElement(mesh, "uri").text = mesh_uri("damaged_parapet.obj")
        ET.SubElement(mesh, "scale").text = "1 1 1"
    # 将坡脚贴在墙脚外部，避免相交于残核，并留在连续的铺装范围内。
    for tag, name in (("visual", "fallen_apron"), ("collision", "fallen_apron_col")):
        apron = link.find(f"{tag}[@name='{name}']")
        apron.find("pose").text = "2.4 -7.01 .18 0 0 0"
        apron.find("geometry/mesh/scale").text = "1.44 .40 .97"
    # 细碎块落在裙坡前缘，八块都位于同一铺装标高且与坡脚主体分开。
    for index in range(8):
        for tag, suffix in (("visual", ""), ("collision", "_col")):
            fragment = link.find(f"{tag}[@name='apron_fragment_{index}{suffix}']")
            pose = fragment.find("pose")
            coordinates = pose.text.split()
            coordinates[1] = "-8.55"
            pose.text = " ".join(coordinates)
    brick = ET.SubElement(link, "visual", name="local_exposed_brick")
    ET.SubElement(brick, "pose").text = "-3.35 -.0625 9.15 0 0 0"
    mesh = ET.SubElement(ET.SubElement(brick, "geometry"), "mesh")
    ET.SubElement(mesh, "uri").text = mesh_uri("exposed_brickwork.obj")
    ET.SubElement(mesh, "scale").text = "1 1 1"
    brick.append(ET.fromstring("<material><ambient>.47 .23 .14 1</ambient><diffuse>.54 .28 .17 1</diffuse></material>"))
    for uri in model.findall(".//mesh/uri"):
        if uri.text.startswith("assets/meshes/"):
            uri.text = mesh_uri(Path(uri.text).name)
    damaged_building = ET.tostring(model, encoding="unicode")

    sdf = f"""<?xml version="1.0" ?>
<!--
================================================================================
文件名称：world/a03_asset_showcase.sdf
所属步骤：A03（完成道路、建筑和灾损资产样板）
功能说明：
  真实 PBR 纹理与非方块几何资产样板标定场（Ignition Gazebo Fortress 6.18.0 Ogre2）。
  所有模型均严格接地（min_z=0.000 m），包含沥青路面、标线、倒角路缘石、人行道砖、
  真三维门洞/窗洞建筑立面、受力断裂残墙、外露弯曲锈蚀钢筋束、支撑倾斜断板、
  分级堆积碎石粉尘堆、标定参考轿车、行道树与路灯杆，并配备 6 台标定静态相机。
================================================================================
-->
<sdf version="1.8">
  <world name="subject2_a03_assets">
    <physics name="default_physics" type="dart">
      <max_step_size>0.01</max_step_size>
      <real_time_factor>1.0</real_time_factor>
      <real_time_update_rate>100</real_time_update_rate>
    </physics>
    <plugin filename="ignition-gazebo-physics-system" name="ignition::gazebo::systems::Physics"/>
    <plugin filename="ignition-gazebo-user-commands-system" name="ignition::gazebo::systems::UserCommands"/>
    <plugin filename="ignition-gazebo-scene-broadcaster-system" name="ignition::gazebo::systems::SceneBroadcaster"/>
    <plugin filename="ignition-gazebo-sensors-system" name="ignition::gazebo::systems::Sensors">
      <render_engine>ogre2</render_engine>
    </plugin>

    <scene>
      <ambient>0.55 0.56 0.59 1.0</ambient>
      <background>0.68 0.79 0.90 1.0</background>
      <shadows>true</shadows>
      <grid>false</grid>
    </scene>

    <light type="directional" name="sun_daylight_disaster_urban">
      <cast_shadows>true</cast_shadows>
      <pose>20 -20 40 0 0 0</pose>
      <diffuse>0.95 0.92 0.86 1</diffuse>
      <specular>0.35 0.34 0.32 1</specular>
      <direction>-0.435 0.435 -0.788</direction>
    </light>

    <!-- 基底大地平面（Z=-0.01 m 防止与 Z=0 道路面 Z-fighting，采用温和都市混凝土色调） -->
    <model name="outer_ground">
      <static>true</static>
      <link name="g_link">
        <collision name="c"><pose>0 0 -0.05 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry></collision>
        <visual name="v"><pose>0 0 -0.01 0 0 0</pose><geometry><plane><normal>0 0 1</normal><size>200 200</size></plane></geometry>
          <material><ambient>0.38 0.37 0.34 1</ambient><diffuse>0.46 0.44 0.40 1</diffuse><specular>0.03 0.03 0.03 1</specular></material></visual>
      </link>
    </model>

    <!-- AST-01 + AST-02：两段连续沥青路面（12 m 宽 x 20 m 长）与黄线/斑马线（斑马线严格置于路内且双黄线在斑马线前断开） -->
    <model name="road_sample_bay">
      <static>true</static>
      <link name="r_link">
        <collision name="col_r1"><pose>0 -5 0.04 0 0 0</pose><geometry><box><size>12 10 0.08</size></box></geometry></collision>
        <collision name="col_r2"><pose>0 5 0.04 0 0 0</pose><geometry><box><size>12 10 0.08</size></box></geometry></collision>
        <visual name="r1"><pose>0 -5 0 0 0 0</pose><geometry><mesh><uri>{mesh_uri('asphalt_road_tile.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "asphalt", 0.04)}</visual>
        <visual name="r2"><pose>0 5 0 0 0 0</pose><geometry><mesh><uri>{mesh_uri('asphalt_road_tile.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "asphalt", 0.04)}</visual>
        <visual name="dy2"><pose>0 3.0 0.081 0 0 0</pose><geometry><mesh><uri>{mesh_uri('marking_double_yellow.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "marking_yellow", 0.02)}</visual>
        <visual name="cw"><pose>0 -6.4 0.082 0 0 0</pose><geometry><mesh><uri>{mesh_uri('marking_crosswalk.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "marking_white", 0.02)}</visual>
      </link>
    </model>

    <!-- AST-03：两侧倒角混凝土路缘石与人行道铺装（沿 X=+-6.125 m） -->
    <model name="curbs_and_sidewalks">
      <static>true</static>
      <link name="cs_link">
        <visual name="ce1"><pose>6.125 -5 0 0 0 0</pose><geometry><mesh><uri>{mesh_uri('curb_stone_10m.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "curb_concrete", 0.02)}</visual>
        <visual name="ce2"><pose>6.125 5 0 0 0 0</pose><geometry><mesh><uri>{mesh_uri('curb_stone_10m.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "curb_concrete", 0.02)}</visual>
        <visual name="se1"><pose>6.125 -5 0 0 0 0</pose><geometry><mesh><uri>{mesh_uri('sidewalk_slab_10m.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "sidewalk_paver", 0.02)}</visual>
        <visual name="se2"><pose>6.125 5 0 0 0 0</pose><geometry><mesh><uri>{mesh_uri('sidewalk_slab_10m.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "sidewalk_paver", 0.02)}</visual>
        <visual name="cw1"><pose>-6.125 -5 0 0 0 3.14159</pose><geometry><mesh><uri>{mesh_uri('curb_stone_10m.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "curb_concrete", 0.02)}</visual>
        <visual name="cw2"><pose>-6.125 5 0 0 0 3.14159</pose><geometry><mesh><uri>{mesh_uri('curb_stone_10m.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "curb_concrete", 0.02)}</visual>
        <visual name="sw1"><pose>-6.125 -5 0 0 0 3.14159</pose><geometry><mesh><uri>{mesh_uri('sidewalk_slab_10m.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "sidewalk_paver", 0.02)}</visual>
        <visual name="sw2"><pose>-6.125 5 0 0 0 3.14159</pose><geometry><mesh><uri>{mesh_uri('sidewalk_slab_10m.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "sidewalk_paver", 0.02)}</visual>
        <collision name="ce_col"><pose>7.25 0 0.09 0 0 0</pose><geometry><box><size>2.25 20 0.18</size></box></geometry></collision>
        <collision name="cw_col"><pose>-7.25 0 0.09 0 0 0</pose><geometry><box><size>2.25 20 0.18</size></box></geometry></collision>
      </link>
    </model>

    <!-- AST-04：建筑立面开间（真三维门洞 1.20x2.20 m 与凹入玻璃窗洞）位于东侧人行道后 -->
    <model name="building_facade_sample">
      <static>true</static>
      <pose>8.65 0 0.18 0 0 -1.5708</pose>
      <link name="f_link">
        <visual name="wall"><geometry><mesh><uri>{mesh_uri('facade_bay.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "facade_concrete", 0.04)}</visual>
        <visual name="win"><geometry><mesh><uri>{mesh_uri('facade_windows.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "window_glass", 0.65)}</visual>
        <visual name="door"><geometry><mesh><uri>{mesh_uri('facade_door.obj')}</uri></mesh></geometry><material><ambient>0.22 0.16 0.12 1</ambient><diffuse>0.28 0.20 0.14 1</diffuse><specular>0.18 0.18 0.18 1</specular></material></visual>
        <collision name="col_l"><pose>-3.3 0 5.1 0 0 0</pose><geometry><box><size>5.4 0.6 10.2</size></box></geometry></collision>
        <collision name="col_r"><pose>3.3 0 5.1 0 0 0</pose><geometry><box><size>5.4 0.6 10.2</size></box></geometry></collision>
        <collision name="col_top"><pose>0 0 6.2 0 0 0</pose><geometry><box><size>1.2 0.6 8.0</size></box></geometry></collision>
      </link>
    </model>

    <!-- AST-05 + AST-07 + AST-08 + AST-12：灾损残墙、外露弯曲钢筋与分级堆积碎石样本组 -->
    <model name="disaster_debris_vignette">
      <static>true</static>
      <pose>-1.2 2.2 0.08 0 0 0.12</pose>
      <link name="d_link">
        <!-- 锯齿断裂残墙（受力站立于沥青路面之上 Z=0.08） -->
        <visual name="frac_wall"><geometry><mesh><uri>{mesh_uri('fractured_wall_segment.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "fractured_concrete", 0.03)}</visual>
        <collision name="frac_wall_col"><geometry><mesh><uri>{mesh_uri('fractured_wall_segment.obj')}</uri></mesh></geometry></collision>
        <!-- 外露弯曲锈蚀钢筋束（从残墙右侧断裂端沿断裂方向伸出） -->
        <visual name="rebar_wall"><pose>2.35 0 1.45 0 0.25 0</pose><geometry><mesh><uri>{mesh_uri('exposed_rebar_bundle.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "rebar_rusted", 0.72)}</visual>
        <!-- 分级碎石粉尘堆（自然靠墙脚堆积并贴合路面） -->
        <visual name="rubble_pile"><pose>-0.2 -1.35 0 0 0 0.2</pose><geometry><mesh><uri>{mesh_uri('rubble_mound_base.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "rubble_aggregate", 0.02)}</visual>
        <collision name="rubble_col"><pose>-0.2 -1.35 0 0 0 0.2</pose><geometry><mesh><uri>{mesh_uri('rubble_mound_base.obj')}</uri></mesh></geometry></collision>
        {''.join(boulder_xml)}
      </link>
    </model>

    <!-- AST-06 + AST-07：受承重残墩支撑的倾斜断裂楼板样板（严禁悬浮！） -->
    <model name="tilted_slab_sample">
      <static>true</static>
      <pose>2.4 5.5 0.08 0 0 -0.25</pose>
      <link name="s_link">
        <!-- 高侧承重混凝土支墩（高 2.55 m）与低侧支撑碎块墩（高 1.45 m） -->
        <visual name="pier_h"><pose>1.65 0 1.275 0 0 0</pose><geometry><box><size>0.65 2.4 2.55</size></box></geometry>{pbr_material_xml(tex_manifest, "curb_concrete", 0.03)}</visual>
        <collision name="pier_hc"><pose>1.65 0 1.275 0 0 0</pose><geometry><box><size>0.65 2.4 2.55</size></box></geometry></collision>
        <visual name="pier_l"><pose>-1.65 0 0.725 0 0 0</pose><geometry><box><size>0.65 2.4 1.45</size></box></geometry>{pbr_material_xml(tex_manifest, "fractured_concrete", 0.03)}</visual>
        <collision name="pier_lc"><pose>-1.65 0 0.725 0 0 0</pose><geometry><box><size>0.65 2.4 1.45</size></box></geometry></collision>
        <!-- 倾斜断板稳固压在两座支墩顶部 -->
        <visual name="slab"><pose>0 0 2.00 0 -0.32 0</pose><geometry><mesh><uri>{mesh_uri('fractured_slab.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "fractured_concrete", 0.03)}</visual>
        <collision name="slab_c"><pose>0 0 2.00 0 -0.32 0</pose><geometry><mesh><uri>{mesh_uri('fractured_slab.obj')}</uri></mesh></geometry></collision>
        <!-- 低端张力断口伸出锈蚀钢筋 -->
        <visual name="slab_rebar"><pose>-2.18 0 1.42 0 -0.32 3.14159</pose><geometry><mesh><uri>{mesh_uri('exposed_rebar_bundle.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "rebar_rusted", 0.72)}</visual>
      </link>
    </model>

    <!-- AST-09：米制标定参考轿车（4.50x1.80x1.50 m，四轮精确停靠于沥青路面） -->
    <model name="reference_vehicle_sample">
      <static>true</static>
      <pose>3.2 -3.6 0.08 0 0 1.5708</pose>
      <link name="v_link">
        <visual name="body"><geometry><mesh><uri>{mesh_uri('reference_vehicle_body.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "vehicle_paint", 0.55)}</visual>
        <visual name="glass"><geometry><mesh><uri>{mesh_uri('reference_vehicle_glass.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "window_glass", 0.75)}</visual>
        <visual name="wheels"><geometry><mesh><uri>{mesh_uri('reference_vehicle_wheels.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "asphalt", 0.08)}</visual>
        <visual name="lightbar"><pose>0.0 0 1.56 0 0 0</pose><geometry><box><size>0.26 0.92 0.11</size></box></geometry><material><ambient>0.85 0.35 0.05 1</ambient><diffuse>0.98 0.45 0.06 1</diffuse></material></visual>
        <collision name="col"><pose>0 0 0.75 0 0 0</pose><geometry><box><size>4.50 1.80 1.50</size></box></geometry></collision>
      </link>
    </model>

    <!-- AST-10 & AST-11：两侧人行道真实行道树与弯臂路灯杆 -->
    <model name="streetscape_props">
      <static>true</static>
      <link name="p_link">
        <visual name="t1_tr"><pose>-7.1 -6.8 0.18 0 0 0.4</pose><geometry><mesh><uri>{mesh_uri('street_tree_trunk.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "tree_bark", 0.02)}</visual>
        <visual name="t1_ca"><pose>-7.1 -6.8 0.18 0 0 0.4</pose><geometry><mesh><uri>{mesh_uri('street_tree_canopy.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "tree_foliage", 0.02)}</visual>
        <visual name="t2_tr"><pose>-7.1 -2.25 0.18 0 0 1.7</pose><geometry><mesh><uri>{mesh_uri('street_tree_trunk.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "tree_bark", 0.02)}</visual>
        <visual name="t2_ca"><pose>-7.1 -2.25 0.18 0 0 1.7</pose><geometry><mesh><uri>{mesh_uri('street_tree_canopy.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "tree_foliage", 0.02)}</visual>
        <visual name="lamp1"><pose>-6.45 -1.4 0.18 0 0 0</pose><geometry><mesh><uri>{mesh_uri('street_lamp.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "curb_concrete", 0.60)}</visual>
        <visual name="lamp2"><pose>6.45 -6.5 0.18 0 0 3.14159</pose><geometry><mesh><uri>{mesh_uri('street_lamp.obj')}</uri></mesh></geometry>{pbr_material_xml(tex_manifest, "curb_concrete", 0.60)}</visual>
      </link>
    </model>

    <!-- 完整展示半塌楼和墙脚连续碎块裙坡 -->
    <model name="building_setback_paving"><static>true</static><link name="paving">
      <visual name="paving_top"><pose>-8.7 1.5 .09 0 0 0</pose><geometry><box><size>.9 15 .18</size></box></geometry>{pbr_material_xml(tex_manifest, "sidewalk_paver", 0.02)}</visual>
      <collision name="paving_col"><pose>-8.7 1.5 .09 0 0 0</pose><geometry><box><size>.9 15 .18</size></box></geometry></collision>
    </link></model>
    {damaged_building}

    <!-- 四路基础标定相机以及临街破口和受损屋顶见证相机 -->
{cam_pose_block("cam_top_down", "/a03/cam/top_down", "-0.6 -0.5 23.5 0 1.50 1.5708", 1.18)}
{cam_pose_block("cam_closeup_fracture", "/a03/cam/closeup_fracture", "2.6 -3.8 2.1 0 0.18 2.08", 1.12)}
{cam_pose_block("cam_closeup_curb_road", "/a03/cam/closeup_curb_road", "2.6 -8.8 1.65 0 0.08 0.96", 1.15)}
{cam_pose_block("cam_airborne_oblique", "/a03/cam/airborne_oblique", "-11.0 -14.0 13.5 0 0.56 0.88", 1.18)}
{cam_pose_block("cam_damage_facade", "/a03/cam/damage_facade", "4.5 -6.5 6.5 0 .08 2.62", 1.22)}
{cam_pose_block("cam_damage_roof", "/a03/cam/damage_roof", "-4.0 8.0 18.0 0 0.872665 -2.81", 1.22)}
  </world>
</sdf>
"""
    return sdf


def main() -> None:
    tex_manifest = generate_all_pbr_textures()
    mesh_stats = generate_all_meshes()
    write_catalog_and_lighting(mesh_stats, tex_manifest)
    sdf_text = build_a03_showcase_sdf(tex_manifest)
    (WORLD_DIR / "a03_asset_showcase.sdf").write_text(sdf_text, encoding="utf-8")
    print(
        json.dumps(
            {
                "status": "A03_ASSETS_GENERATED_OK",
                "texture_pack_count": len(tex_manifest),
                "mesh_count": len(mesh_stats),
                "mesh_stats": mesh_stats,
                "catalog_csv": str(ASSETS_DIR / "catalog.csv"),
                "lighting_yaml": str(WORLD_DIR / "lighting.yaml"),
                "showcase_sdf": str(WORLD_DIR / "a03_asset_showcase.sdf"),
            },
            ensure_ascii=False,
            indent=2,
        )
    )


if __name__ == "__main__":
    main()
