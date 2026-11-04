"""Offline table observations only; deliberately contains no robot execution API."""
import argparse
import json
from pathlib import Path

import numpy as np


def estimate_table(points, table_mask, up, *, footprint_radius, object_height,
                   cell_size=0.01, edge_margin=0.02, plane_tolerance=0.008,
                   max_tilt_degrees=10.0):
    points = np.asarray(points, dtype=float)
    mask = np.asarray(table_mask)
    up = np.asarray(up, dtype=float)
    if points.ndim != 2 or points.shape[1] != 3 or mask.shape != (len(points),) or mask.dtype != bool:
        raise ValueError('Expected points (N,3) and boolean table_mask (N,)')
    if up.shape != (3,) or not np.isfinite(up).all() or np.linalg.norm(up) < 1e-9:
        raise ValueError('A measured gravity-up vector is required')
    values = [footprint_radius, object_height, cell_size, plane_tolerance]
    if not np.isfinite(values).all() or min(values) <= 0:
        raise ValueError('Object dimensions, grid size and tolerance must be positive')
    if not np.isfinite(edge_margin) or edge_margin < 0 or not 0 < max_tilt_degrees < 90:
        raise ValueError('Invalid edge margin or tilt bound')
    if object_height <= plane_tolerance:
        raise ValueError('Object height must exceed the observation tolerance')
    up = up / np.linalg.norm(up)
    valid = np.isfinite(points).all(axis=1)
    table = points[valid & mask]
    scene = points[valid]
    if len(table) < 30:
        raise ValueError('Insufficient observed tabletop points')
    rng = np.random.default_rng(0)
    sample = table[rng.choice(len(table), min(len(table), 6000), replace=False)]
    best = None
    tilt_cos = np.cos(np.deg2rad(max_tilt_degrees))
    for _ in range(200):
        a, b, c = sample[rng.choice(len(sample), 3, replace=False)]
        normal = np.cross(b-a, c-a)
        norm = np.linalg.norm(normal)
        if norm < 1e-10:
            continue
        normal /= norm
        if normal @ up < 0:
            normal = -normal
        if normal @ up < tilt_cos:
            continue
        inliers = np.abs((sample-a) @ normal) <= plane_tolerance
        if best is None or inliers.sum() > best.sum():
            best = inliers
    if best is None or best.sum() < max(30, .6 * len(sample)):
        raise ValueError('No dominant near-horizontal plane in the selected table region')
    support = sample[best]
    center = support.mean(axis=0)
    _, singular, vectors = np.linalg.svd(support-center, full_matrices=False)
    if singular[1] < cell_size:
        raise ValueError('Table observations are collinear or too narrow')
    normal = vectors[-1]
    if normal @ up < 0:
        normal = -normal
    if normal @ up < tilt_cos:
        raise ValueError('Refined table plane exceeds tilt bound')
    distances = (table-center) @ normal
    inliers = np.abs(distances) <= plane_tolerance
    if inliers.sum() < 30 or inliers.mean() < .6:
        raise ValueError('Refined plane has insufficient support')
    support = table[inliers]
    # Coordinates are local to the fitted plane, not world/base XY.
    axis = np.eye(3)[np.argmin(np.abs(normal))]
    u = np.cross(axis, normal)
    u /= np.linalg.norm(u)
    v = np.cross(normal, u)
    basis = np.column_stack((u, v))
    uv = (support-center) @ basis
    origin = uv.min(axis=0)
    cells = np.floor((uv-origin) / cell_size).astype(int)
    shape = cells.max(axis=0) + 1
    if int(shape[0]) * int(shape[1]) > 1_000_000:
        raise ValueError('Observed region is too large for the selected grid size')
    observed = np.zeros(tuple(shape), dtype=bool)
    observed[cells[:, 0], cells[:, 1]] = True
    # Every above-plane scene return in the object-height slab is an obstacle,
    # including returns outside the semantic tabletop mask.
    heights = (scene-center) @ normal
    obstacle_uv = (scene[(heights > plane_tolerance) &
                         (heights <= object_height + plane_tolerance)]-center) @ basis
    obstacle_cells = np.floor((obstacle_uv-origin) / cell_size).astype(int)
    inside = ((obstacle_cells >= 0) & (obstacle_cells < shape)).all(axis=1)
    obstacle_cells = obstacle_cells[inside]
    observed[obstacle_cells[:, 0], obstacle_cells[:, 1]] = False
    # A containing square is conservative for the circular object footprint.
    # Unknown cells and out-of-bounds cells remain blocked; never fill a hull.
    radius_cells = int(np.ceil((footprint_radius + edge_margin) / cell_size))
    side = 2 * radius_cells + 1
    candidates = np.empty((0, 3))
    if side <= min(shape):
        integral = np.pad(observed.astype(np.int64), ((1, 0), (1, 0))).cumsum(0).cumsum(1)
        sums = (integral[side:, side:] - integral[:-side, side:]
                - integral[side:, :-side] + integral[:-side, :-side])
        indices = np.argwhere(sums == side * side) + radius_cells
        candidate_uv = origin + (indices + .5) * cell_size
        candidates = center + candidate_uv @ basis.T
    return {
        'status': 'surface_candidates_only' if len(candidates) else 'no_supported_candidate',
        'execution_ready': False,
        'frame': 'arm_base',
        'plane': {'normal': normal.tolist(), 'offset_m': float(-normal @ center)},
        'observed_center_base_m': support.mean(axis=0).tolist(),
        'height_along_up_m': float(support.mean(axis=0) @ up),
        'fit_rms_m': float(np.sqrt(np.mean(distances[inliers] ** 2))),
        'inlier_fraction': float(inliers.mean()),
        'observed_extent_uv_m': np.ptp(uv, axis=0).tolist(),
        'grid_cell_m': cell_size,
        'footprint_radius_m': footprint_radius,
        'object_height_m': object_height,
        'candidate_centers_base_m': candidates.tolist(),
        'limitation': 'Observed support only; full robot collision planning and contact verification are required.',
    }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--cloud', type=Path, required=True)
    parser.add_argument('--footprint-radius', type=float, required=True)
    parser.add_argument('--object-height', type=float, required=True)
    parser.add_argument('--output', type=Path, required=True)
    args = parser.parse_args()
    try:
        with np.load(args.cloud, allow_pickle=False) as data:
            result = estimate_table(data['points_base'], data['table_mask'], data['up_base'],
                                    footprint_radius=args.footprint_radius,
                                    object_height=args.object_height)
    except (ValueError, KeyError, OSError) as exc:
        parser.exit(2, f'Table analysis failed: {exc}\n')
    args.output.write_text(json.dumps(result, indent=2, allow_nan=False) + '\n')
    print(result['status'] + '; execution_ready=false')


if __name__ == '__main__':
    main()
