"""形状判别：正方体 (cube) vs 球体 (sphere)，依据深度点云的三维几何。

思路（不依赖机器学习，全部可解释、可调参）
-------------------------------------------
1. **平面/多面片**：正方体可见面是 1~3 个平面片。用 RANSAC 依次提平面：
   若 2~3 个平面能覆盖 ≥90% 的点 → 一定是多面体（正方体）。
   若主平面很平（RMS 小）且厚度占比小 → 单面可见的正方体。
2. **球拟合**：RANSAC 球拟合 + 最小二乘精修。关键判据是 **半径尺度**
   ``radius_scale = 拟合半径 / 物体视在半径``：
   - 真球体 ≈ 1；
   - 平面片会被拟合成"半径远大于物体尺寸"的大球（radius_scale ≫ 1）；
   - 因此只接受 ``radius_scale`` 在 [0.55, 2.2] 且残差、平面改善比都好的情况。
3. **法向集中度**：球面法向连续变化（集中度低），平面片法向高度集中。

所有中间特征都会写进 JSON 话题，方便用真实物体再调阈值。
"""

from __future__ import annotations

import math
from dataclasses import dataclass
from typing import Dict, Optional, Tuple

import numpy as np

from .detection import (PlaneFit, ShapeClass, ShapeFeatures, ShapeResult,
                        SphereFit)


@dataclass
class ShapeConfig:
    """形状判别参数。距离单位一律是米。"""

    # ---- 通用 ----
    min_points: int = 80                 # 点数太少不判形状
    min_extent_m: float = 0.020          # 物体最大边长小于 2cm 时难以判形状
    ransac_iterations: int = 120
    ransac_max_points: int = 2500        # 评估内点时最多用的点数（性能）
    random_seed: int = 12345

    # ---- 自适应阈值（按实测深度噪声缩放，真机噪声随距离变大） ----
    adaptive_thresholds: bool = True
    noise_threshold_scale: float = 2.5
    plane_threshold_min_m: float = 0.0025
    plane_threshold_max_m: float = 0.012
    sphere_threshold_scale: float = 3.0
    sphere_threshold_min_m: float = 0.005
    sphere_threshold_max_m: float = 0.016

    # ---- 平面 ----
    plane_inlier_threshold_m: float = 0.004
    facet_min_inlier_ratio: float = 0.10     # 一个面片至少占全体的 10%
    facet_max_count: int = 3
    facet_coverage_cube: float = 0.85        # 面片模型覆盖 >=85% -> 多面体（正方体）
    cube_plane_global_rms_max_m: float = 0.0055
    cube_plane_inlier_ratio_min: float = 0.80
    cube_thickness_ratio_max: float = 0.35   # 厚度/宽度，球体约 0.5~0.7

    # ---- 球 ----
    sphere_inlier_threshold_m: float = 0.006
    sphere_iterations: int = 120
    sphere_radius_min_m: float = 0.008
    sphere_radius_max_m: float = 0.30
    sphere_rms_max_m: float = 0.008
    radius_scale_min: float = 0.75           # 拟合半径 / 视在半径，实测球 0.94~1.01
    radius_scale_max: float = 1.40
    sphere_inlier_ratio_min: float = 0.80    # 真球几乎所有点都在 6mm 内
    sphere_min_points: int = 400              # 点太少时球拟合不可信（小背景块）
    sphere_plane_ratio_max: float = 0.60     # sphere_rms / plane_global_rms
    sphere_facet_ratio_max: float = 0.50     # sphere_rms / facet_p90（实测球 ~0.29, 立方 ~1.31）

    # ---- 法向 ----
    normal_max_neighbor_diff_m: float = 0.030
    normal_angle_deg: float = 25.0
    normal_min_count: int = 60
    normal_concentration_cube: float = 0.80
    normal_concentration_sphere: float = 0.60


@dataclass
class _PlaneRansac:
    normal: np.ndarray
    offset: float
    rms: float
    inlier_ratio: float
    inlier_count: int
    inlier_mask: np.ndarray


class ShapeClassifier:
    """基于深度点云的 cube / sphere 判别器（纯 numpy，可单测）。"""

    def __init__(self, config: Optional[ShapeConfig] = None) -> None:
        self.cfg = config or ShapeConfig()
        self._rng = np.random.default_rng(self.cfg.random_seed)

    # ================================================================== 对外
    def classify(self, points_grid: np.ndarray, valid_mask: Optional[np.ndarray] = None) -> ShapeResult:
        """判定形状。

        Parameters
        ----------
        points_grid : (H, W, 3) float
            相机坐标系点云网格，无效处可为 NaN 或配合 ``valid_mask``。
        valid_mask : (H, W) bool, optional
            参与判定的像素（已经过颜色 mask 与深度窗过滤）。缺省用有限值像素。
        """
        grid = np.asarray(points_grid, dtype=np.float64)
        if valid_mask is None:
            valid = np.isfinite(grid[..., 2])
        else:
            valid = np.asarray(valid_mask, dtype=bool) & np.isfinite(grid[..., 2])

        pts = grid[valid]
        feats = ShapeFeatures(n_points=int(len(pts)))
        result = ShapeResult(features=feats)

        if len(pts) < max(3, self.cfg.min_points):
            result.reason = 'too_few_points'
            return result

        # ---- 由局部拉普拉斯估计深度噪声，自适应平面/球阈值 ----
        sigma = self._estimate_noise(grid, valid)
        feats.noise_sigma = sigma
        plane_thr = self.cfg.plane_inlier_threshold_m
        sphere_thr = self.cfg.sphere_inlier_threshold_m
        if self.cfg.adaptive_thresholds and sigma > 0.0:
            plane_thr = float(np.clip(self.cfg.noise_threshold_scale * sigma,
                                      self.cfg.plane_threshold_min_m,
                                      self.cfg.plane_threshold_max_m))
            sphere_thr = float(np.clip(self.cfg.sphere_threshold_scale * sigma,
                                       self.cfg.sphere_threshold_min_m,
                                       self.cfg.sphere_threshold_max_m))
        feats.plane_threshold = plane_thr

        mins = pts.min(axis=0)
        maxs = pts.max(axis=0)
        ext = maxs - mins
        feats.width, feats.height, feats.thickness = (float(ext[0]), float(ext[1]), float(ext[2]))
        feats.depth_span = float(pts[:, 2].max() - pts[:, 2].min())

        # ---- 全局最小二乘平面 ----
        plane = PlaneFit()
        ls = self._ls_plane(pts)
        if ls is not None:
            n_glob, off_glob, rms_glob = ls
            plane.normal = n_glob
            plane.offset = off_glob
            plane.global_rms = float(rms_glob)
        else:
            result.reason = 'degenerate_points'
            return result

        # ---- RANSAC 平面 + 多面片 ----
        rp = self._ransac_plane(pts, plane_thr, self.cfg.ransac_iterations)
        if rp is not None:
            plane.normal = rp.normal
            plane.offset = rp.offset
            plane.rms = rp.rms
            plane.inlier_ratio = rp.inlier_ratio
            plane.inlier_count = rp.inlier_count

        feats.plane_rms = plane.rms
        feats.plane_global_rms = plane.global_rms
        feats.plane_inlier_ratio = plane.inlier_ratio

        facet_count, facet_coverage, facet_p90, facets = self._extract_facets(pts, plane_thr)
        feats.facet_count = facet_count
        feats.facet_orientations = self._facet_orientations(facets)
        feats.facet_coverage = facet_coverage
        feats.facet_p90 = facet_p90

        # ---- PCA 平面度 ----
        feats.pca_planarity = self._planarity(pts)

        # ---- 球拟合 ----
        sphere = self._ransac_sphere(pts, sphere_thr)
        feats.sphere_valid = sphere.valid
        feats.sphere_radius = sphere.radius
        feats.sphere_rms = sphere.rms
        feats.sphere_inlier_ratio = sphere.inlier_ratio
        if sphere.valid and plane.global_rms > 1e-9:
            feats.sphere_plane_ratio = float(sphere.rms / plane.global_rms)

        # ---- 法向 ----
        normals = self._normals(grid, valid)
        n_clusters, concentration, n_coverage = self._normal_stats(normals)
        feats.normal_count = int(len(normals))
        feats.normal_clusters = n_clusters
        feats.normal_concentration = concentration
        feats.normal_coverage = n_coverage

        # ---- 决策 ----
        shape, confidence, scores, reason = self._decide(feats, plane, sphere)
        result.shape = shape
        result.confidence = confidence
        result.scores = scores
        result.reason = reason
        result.plane = plane
        result.sphere = sphere
        result.facets = list(facets)
        return result

    # ============================================================== 几何工具
    @staticmethod
    def _ls_plane(points: np.ndarray) -> Optional[Tuple[np.ndarray, float, float]]:
        """最小二乘平面：返回 (单位法向, 偏移, 全部点 RMS)。"""
        if len(points) < 3:
            return None
        center = points.mean(axis=0)
        q = points - center
        try:
            _, _, vt = np.linalg.svd(q, full_matrices=False)
        except np.linalg.LinAlgError:
            return None
        normal = vt[-1]
        norm = float(np.linalg.norm(normal))
        if norm < 1e-12:
            return None
        normal = normal / norm
        if normal[2] > 0.0:            # 正面朝向相机（相机看 +Z）
            normal = -normal
        res = q @ normal
        rms = float(np.sqrt(np.mean(res * res)))
        offset = float(normal @ center)
        return normal, offset, rms

    def _ransac_plane(self, points: np.ndarray, thresh: float,
                      iterations: int) -> Optional[_PlaneRansac]:
        n = len(points)
        if n < 3:
            return None
        iters = int(max(1, iterations))
        idx = self._rng.integers(0, n, size=(iters, 3))
        p0, p1, p2 = points[idx[:, 0]], points[idx[:, 1]], points[idx[:, 2]]
        cross = np.cross(p1 - p0, p2 - p0)
        lengths = np.linalg.norm(cross, axis=1)
        ok = lengths > 1e-10
        if not np.any(ok):
            return None
        normals = cross[ok] / lengths[ok, None]
        offsets = np.einsum('ij,ij->i', normals, p0[ok])

        step = max(1, int(math.ceil(n / float(self.cfg.ransac_max_points))))
        sub = points[::step]
        dist = np.abs(sub @ normals.T - offsets[None, :])   # (m, k)
        counts = np.count_nonzero(dist <= thresh, axis=0)
        best = int(np.argmax(counts))
        normal, offset = normals[best], float(offsets[best])

        # 用全部内点做最小二乘精修
        mask = np.abs(points @ normal - offset) <= thresh
        if int(mask.sum()) >= 3:
            inliers = points[mask]
            stride = max(1, int(math.ceil(len(inliers) / 4000.0)))
            refined = self._ls_plane(inliers[::stride])
            if refined is not None:
                normal, offset, _ = refined
        dist_all = np.abs(points @ normal - offset)
        inlier_mask = dist_all <= thresh
        count = int(inlier_mask.sum())
        if count == 0:
            return None
        rms = float(np.sqrt(np.mean(dist_all[inlier_mask] ** 2)))
        return _PlaneRansac(normal=normal, offset=float(offset), rms=rms,
                            inlier_ratio=count / float(n), inlier_count=count,
                            inlier_mask=inlier_mask)

    def _extract_facets(self, points: np.ndarray, thresh: float
                        ) -> Tuple[int, float, float, list]:
        """依次提取最多 ``facet_max_count`` 个平面片。

        返回 (面片数, 覆盖率, 到最近面片距离的 p90, 面片列表)。
        覆盖率对正方体接近 1、对球体只有 0.6~0.8，是判别主依据。
        """
        total = float(len(points))
        remaining = points
        facets = []
        for _ in range(int(self.cfg.facet_max_count)):
            if len(remaining) < max(12, self.cfg.min_points):
                break
            fit = self._ransac_plane(remaining, thresh, self.cfg.ransac_iterations)
            if fit is None:
                break
            ratio_total = fit.inlier_count / total
            if ratio_total < self.cfg.facet_min_inlier_ratio:
                break
            facets.append((fit.normal.copy(), float(fit.offset), float(ratio_total)))
            remaining = remaining[~fit.inlier_mask]
        coverage = float(sum(f[2] for f in facets))
        p90 = 0.0
        if facets:
            normals = np.stack([f[0] for f in facets], axis=0)
            offsets = np.array([f[1] for f in facets], dtype=float)
            dist_all = np.abs(points @ normals.T - offsets[None, :]).min(axis=1)
            p90 = float(np.percentile(dist_all, 90.0))
        return len(facets), coverage, p90, facets

    @staticmethod
    def _facet_orientations(facets, angle_deg: float = 15.0) -> int:
        """面片里“真正不同的朝向”数量。

        同一个面被切成多片（法向几乎平行）只算一个朝向；正方体至少要有
        两个不同朝向的面片（例如正面 + 侧面），才算「多面片」证据。
        """
        cos_thr = math.cos(math.radians(angle_deg))
        clusters = []
        for normal, _offset, _ratio in facets:
            n = np.asarray(normal, dtype=float)
            n = n / max(float(np.linalg.norm(n)), 1e-12)
            if all(abs(float(n @ c)) < cos_thr for c in clusters):
                clusters.append(n)
        return len(clusters)

    @staticmethod
    def _planarity(points: np.ndarray) -> float:
        """PCA 平面度 (λ2-λ3)/λ1。"""
        if len(points) < 3:
            return 0.0
        q = points - points.mean(axis=0)
        cov = (q.T @ q) / float(len(points))
        try:
            ev = np.linalg.eigvalsh(cov)
        except np.linalg.LinAlgError:
            return 0.0
        ev = np.sort(ev)[::-1]
        if ev[0] <= 1e-18:
            return 0.0
        return float(max(0.0, (ev[1] - ev[2]) / ev[0]))

    # ------------------------------------------------------------------ 球
    def _fit_sphere_ls(self, points: np.ndarray) -> Optional[Tuple[np.ndarray, float]]:
        """代数最小二乘球拟合（Kasa）：|p|² = 2c·p + (r²-|c|²)。"""
        if len(points) < 4:
            return None
        a = np.concatenate([2.0 * points, np.ones((len(points), 1))], axis=1)
        b = np.einsum('ij,ij->i', points, points)
        try:
            sol, *_ = np.linalg.lstsq(a, b, rcond=None)
        except np.linalg.LinAlgError:
            return None
        center = sol[:3]
        r2 = sol[3] + float(center @ center)
        if not np.isfinite(r2) or r2 <= 0.0:
            return None
        return center, math.sqrt(r2)

    def _ransac_sphere(self, points: np.ndarray, thresh: float) -> SphereFit:
        n = len(points)
        cfg = self.cfg
        if n < 8:
            return SphereFit()
        iters = int(max(1, cfg.sphere_iterations))
        idx = self._rng.integers(0, n, size=(iters, 4))
        p = points[idx]                                  # (iters, 4, 3)
        a = np.concatenate([2.0 * p, np.ones((iters, 4, 1))], axis=2)
        b = np.einsum('ijk,ijk->ij', p, p)               # (iters, 4)
        # pinv 批量求解，避免退化四边形让 solve 抛异常
        sol = np.einsum('ijk,ik->ij', np.linalg.pinv(a), b)
        centers = sol[:, :3]
        r2 = sol[:, 3] + np.einsum('ij,ij->i', centers, centers)
        ok = np.isfinite(r2) & (r2 > 0.0)
        if not np.any(ok):
            return SphereFit()
        centers = centers[ok]
        radii = np.sqrt(r2[ok])

        step = max(1, int(math.ceil(n / float(cfg.ransac_max_points))))
        sub = points[::step]
        # |p-c|² = |p|² - 2p·c + |c|²，用矩阵乘法算，比广播减法省一个数量级内存
        sub_sq = np.einsum('ij,ij->i', sub, sub)
        cen_sq = np.einsum('ij,ij->i', centers, centers)
        d2 = sub_sq[:, None] - 2.0 * (sub @ centers.T) + cen_sq[None, :]
        resid = np.abs(np.sqrt(np.maximum(d2, 0.0)) - radii[None, :])   # (m, k)
        counts = np.count_nonzero(resid <= thresh, axis=0)
        best = int(np.argmax(counts))
        center, radius = centers[best].copy(), float(radii[best])

        # 内点迭代精修
        for _ in range(3):
            resid_all = np.abs(np.linalg.norm(points - center, axis=1) - radius)
            inliers = resid_all <= thresh
            if int(inliers.sum()) < 4:
                break
            subset = points[inliers]
            stride = max(1, int(math.ceil(len(subset) / 4000.0)))
            refined = self._fit_sphere_ls(subset[::stride])
            if refined is None:
                break
            center, radius = refined

        resid_all = np.abs(np.linalg.norm(points - center, axis=1) - radius)
        inliers = resid_all <= thresh
        count = int(inliers.sum())
        if count < 4:
            return SphereFit(valid=False)
        rms = float(np.sqrt(np.mean(resid_all[inliers] ** 2)))
        valid = bool(np.isfinite(radius) and radius > 0.0)
        return SphereFit(valid=valid, center=center, radius=radius,
                         rms=rms, inlier_ratio=count / float(n))

    # ------------------------------------------------------------------ 噪声
    def _estimate_noise(self, grid: np.ndarray, valid: np.ndarray) -> float:
        """用局部二阶差分（拉普拉斯）估计深度噪声 sigma，与物体形状无关。

        平面/球面在局部都近似光滑，拉普拉斯约等于纯噪声，
        ``sigma = median(|lap|) / (0.6745 * sqrt(6))``。
        """
        z = grid[..., 2]
        ok = valid & np.isfinite(z)
        if z.shape[0] < 3 or z.shape[1] < 3:
            return 0.0
        max_step = 0.03
        parts = []
        m = ok[:, :-2] & ok[:, 1:-1] & ok[:, 2:]
        zm, zc, zp = z[:, :-2], z[:, 1:-1], z[:, 2:]
        cont = m & (np.abs(zm - zc) < max_step) & (np.abs(zp - zc) < max_step)
        parts.append(np.abs(zm - 2.0 * zc + zp)[cont])
        m = ok[:-2, :] & ok[1:-1, :] & ok[2:, :]
        zm, zc, zp = z[:-2, :], z[1:-1, :], z[2:, :]
        cont = m & (np.abs(zm - zc) < max_step) & (np.abs(zp - zc) < max_step)
        parts.append(np.abs(zm - 2.0 * zc + zp)[cont])
        values = np.concatenate(parts)
        if len(values) < 20:
            return 0.0
        return float(np.median(values) / (0.6745 * np.sqrt(6.0)))

    # ------------------------------------------------------------------ 法向
    def _normals(self, grid: np.ndarray, valid: np.ndarray) -> np.ndarray:
        """由点云网格的有限差分算法向，返回 (M,3)，法向统一朝向相机。"""
        if grid.ndim != 3 or grid.shape[0] < 3 or grid.shape[1] < 3:
            return np.empty((0, 3))
        z = grid[..., 2]
        left = np.roll(grid, 1, axis=1)
        right = np.roll(grid, -1, axis=1)
        up = np.roll(grid, 1, axis=0)
        down = np.roll(grid, -1, axis=0)

        finite = np.isfinite
        nb_ok = (finite(left[..., 2]) & finite(right[..., 2])
                 & finite(up[..., 2]) & finite(down[..., 2]))
        diff = np.maximum.reduce([
            np.abs(z - left[..., 2]), np.abs(z - right[..., 2]),
            np.abs(z - up[..., 2]), np.abs(z - down[..., 2])])
        ok = valid & nb_ok & (diff <= self.cfg.normal_max_neighbor_diff_m)
        if ok.shape[0] >= 1:
            ok[:, 0] = False
            ok[:, -1] = False
            ok[0, :] = False
            ok[-1, :] = False

        du = (right - left) * 0.5
        dv = (down - up) * 0.5
        nvec = np.cross(du, dv)
        length = np.linalg.norm(nvec, axis=2)
        good = ok & np.isfinite(length) & (length > 1e-12)
        if not np.any(good):
            return np.empty((0, 3))
        nvec = nvec[good] / length[good, None]
        flip = nvec[:, 2] > 0.0
        nvec[flip] = -nvec[flip]
        return nvec

    def _normal_stats(self, normals: np.ndarray) -> Tuple[int, float, float]:
        """返回 (方向簇数量, 主方向集中度, 覆盖率)。"""
        count = len(normals)
        if count < 3:
            return 0, 0.0, 0.0
        cos_t = math.cos(math.radians(self.cfg.normal_angle_deg))
        remaining = normals
        fractions = []
        for _ in range(3):
            if len(remaining) < 3:
                break
            mean = remaining.mean(axis=0)
            norm = float(np.linalg.norm(mean))
            if norm < 1e-6:
                break
            mean = mean / norm
            sel = (remaining @ mean) >= cos_t
            frac = float(np.count_nonzero(sel)) / float(count)
            if frac < 0.05:
                break
            fractions.append(frac)
            remaining = remaining[~sel]
            if sum(fractions) >= 0.90:
                break
        if not fractions:
            return 0, 0.0, 0.0
        return len(fractions), fractions[0], float(sum(fractions))

    # ------------------------------------------------------------------ 决策
    def _decide(self, f: ShapeFeatures, plane: PlaneFit, sphere: SphereFit
                ) -> Tuple[ShapeClass, float, Dict[str, float], str]:
        """用「球模型 vs 面片模型」的残差对比来判定形状。

        核心量 ``sphere_facet_ratio = sphere_rms / facet_p90``：
        同一个点云上，球模型残差要显著小于最优面片模型残差，才可能是球。
        实测（D435 同款噪声模型）：球 ≈ 0.29，正方体 ≈ 1.31，区分度很大。
        """
        cfg = self.cfg
        scores: Dict[str, float] = {}

        max_extent = max(f.width, f.height)
        if max_extent < cfg.min_extent_m:
            scores['small_object'] = 1.0
            return ShapeClass.UNKNOWN, 0.0, scores, 'too_small'

        apparent_radius = 0.5 * max_extent
        radius_scale = (sphere.radius / apparent_radius
                        if (sphere.valid and apparent_radius > 1e-9) else 0.0)
        thickness_ratio = f.thickness / max(apparent_radius * 2.0, 1e-9)
        facet_residual = f.facet_p90 if f.facet_p90 > 1e-9 else f.plane_global_rms
        sphere_facet_ratio = (f.sphere_rms / facet_residual
                              if (sphere.valid and facet_residual > 1e-9) else 1.0)
        scores.update({
            'radius_scale': float(radius_scale),
            'thickness_ratio': float(thickness_ratio),
            'facet_residual': float(facet_residual),
            'sphere_facet_ratio': float(sphere_facet_ratio),
        })

        # ---------------- 球模型是否成立 ----------------
        sphere_ok = (
            sphere.valid
            and cfg.sphere_radius_min_m <= sphere.radius <= cfg.sphere_radius_max_m
            and cfg.radius_scale_min <= radius_scale <= cfg.radius_scale_max
            and f.sphere_rms <= cfg.sphere_rms_max_m
            and f.sphere_inlier_ratio >= cfg.sphere_inlier_ratio_min
            and sphere_facet_ratio <= cfg.sphere_facet_ratio_max
            and f.n_points >= cfg.sphere_min_points
        )
        if sphere_ok:
            margin = float(np.clip(
                0.5 * (1.0 - sphere_facet_ratio / max(cfg.sphere_facet_ratio_max, 1e-9))
                + 0.5 * (1.0 - min(abs(radius_scale - 1.0) /
                                   max(1.0 - cfg.radius_scale_min, 1e-9), 1.0)),
                0.0, 1.0))
            scores['rule_sphere_fit'] = 1.0
            return ShapeClass.SPHERE, float(0.65 + 0.30 * margin), scores, 'sphere_fit'

        # ---------------- 面片模型是否成立 ----------------
        # 只有一片平面（覆盖率再高）不算多面片证据：可能是背景/桌面碎片
        facet_ok = (f.facet_orientations >= 2
                    and f.facet_coverage >= cfg.facet_coverage_cube - 0.10
                    and sphere_facet_ratio > cfg.sphere_facet_ratio_max)
        flat_ok = (
            f.plane_global_rms <= cfg.cube_plane_global_rms_max_m
            and f.plane_inlier_ratio >= cfg.cube_plane_inlier_ratio_min
            and thickness_ratio <= cfg.cube_thickness_ratio_max
        )
        if facet_ok or flat_ok:
            span = max(1.0 - cfg.facet_coverage_cube, 1e-9)
            conf = 0.62 + 0.28 * float(np.clip(
                (f.facet_coverage - cfg.facet_coverage_cube) / span, 0.0, 1.0))
            if flat_ok:
                conf += 0.03
            if sphere_facet_ratio >= 0.80:
                conf += 0.03
            scores['rule_facet'] = 1.0 if facet_ok else 0.0
            scores['rule_flat'] = 1.0 if flat_ok else 0.0
            return ShapeClass.CUBE, float(np.clip(conf, 0.60, 0.96)), scores,                 ('multifacet' if facet_ok else 'flat_facet')

        # ---------------- 兜底：投票 ----------------
        cube_votes = 0.0
        sphere_votes = 0.0
        if f.plane_inlier_ratio >= 0.85:
            cube_votes += 2.0
        if f.facet_coverage >= cfg.facet_coverage_cube - 0.10:
            cube_votes += 1.0
        if f.normal_clusters <= 2 and f.normal_concentration >= cfg.normal_concentration_cube:
            cube_votes += 1.5
        # 球证据只有在「球面几乎覆盖所有点」且满足硬性半径/残差/点数限制时才计票；
        # 否则投票会绕过前面的严格判据，把弯曲背景/布料硬套成球（报告 L-002）
        sphere_within_limits = (
            sphere.valid
            and f.n_points >= cfg.sphere_min_points
            and cfg.sphere_radius_min_m <= sphere.radius <= cfg.sphere_radius_max_m
            and f.sphere_rms <= cfg.sphere_rms_max_m
            and f.sphere_inlier_ratio >= cfg.sphere_inlier_ratio_min
        )
        if sphere_within_limits and f.sphere_inlier_ratio >= 0.90:
            if cfg.radius_scale_min <= radius_scale <= cfg.radius_scale_max:
                sphere_votes += 2.0
            sphere_votes += 1.5
            if sphere_facet_ratio <= cfg.sphere_facet_ratio_max * 1.5:
                sphere_votes += 1.0
        if (f.normal_count >= cfg.normal_min_count
                and 0.0 < f.normal_concentration <= cfg.normal_concentration_sphere):
            sphere_votes += 1.0
        scores['fallback_cube_votes'] = cube_votes
        scores['fallback_sphere_votes'] = sphere_votes

        total = cube_votes + sphere_votes
        winner = max(cube_votes, sphere_votes)
        if total <= 0.0 or winner < 2.0:
            return ShapeClass.UNKNOWN, 0.0, scores, 'inconclusive'
        margin = abs(cube_votes - sphere_votes) / total
        confidence = float(np.clip(0.30 + 0.35 * margin, 0.30, 0.65))
        if cube_votes > sphere_votes:
            return ShapeClass.CUBE, confidence, scores, 'votes_cube'
        if sphere_votes > cube_votes:
            return ShapeClass.SPHERE, confidence, scores, 'votes_sphere'
        return ShapeClass.UNKNOWN, 0.0, scores, 'tie'
