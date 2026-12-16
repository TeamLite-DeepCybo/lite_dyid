# Copyright (c) 2026
# Licensed under the Apache License, Version 2.0

"""Lite 双臂先静后动辨识。仅约束刚体参数，所有观测均来自原始记录。"""

import json
from itertools import product
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
import pinocchio as pin
from scipy.linalg import block_diag, null_space
from scipy.optimize import LinearConstraint, lsq_linear, minimize

from .common import ARM_JOINTS, DyidError
from .dataset import joint_matrix, read_table
from .fastsolve import load_motion

# 旧 run_meta 只记录轨迹名。新记录使用采集时实际的进入时间和谐波。
LEGACY_PRIORS = {
    'dyid_train_bimanual': dict(frequency_hz=0.011, ramp_sec=60),
    'dyid_train_left': dict(frequency_hz=0.035, ramp_sec=25),
    'dyid_train_right': dict(frequency_hz=0.035, ramp_sec=25),
    'dyid_validate': dict(frequency_hz=0.04, ramp_sec=25),
}


def observations(run, path, lpf_hz, *, training=False):
    meta = Path(run) / 'run_meta.json'
    metadata = json.loads(meta.read_text()) if meta.exists() else {}
    priors = metadata.get('fourier', LEGACY_PRIORS)
    segments = load_motion(path, lpf_hz=lpf_hz, priors=priors)
    for name in dict.fromkeys(s['traj'] for s in segments):
        parts = [s for s in segments if s['traj'] == name]
        dt = np.median(np.diff(parts[0]['t']))
        # 不同采样率的训练记录按运动时长加权，验证保留所有有效帧。
        stride = max(1, round(0.1 / dt)) if training else 1
        record = {key: np.concatenate([s[key][s['keep']] for s in parts])[::stride]
                  for key in ('q', 'v', 'a', 'tau', 't')}
        if not len(record['t']):
            raise DyidError(f'{path}: {name} 无有效运动帧')
        travel = np.ptp(np.concatenate([s['cmd'] for s in parts]), axis=0)
        record['active'] = np.repeat(travel.reshape(2, 7).max(axis=1) > 1e-4, 7)
        yield record


def gravity_blocks(robot, poses):
    model = robot.model
    data = model.createData()
    zero = np.zeros(model.nv)
    cols = (10 * np.arange(len(robot.link_joints))[:, None] + np.arange(4)).ravel()
    return np.stack([pin.computeJointTorqueRegressor(model, data, robot.q_from_list(q),
                                                     zero, zero)[robot.arm_v][:, cols]
                     for q in poses])


def select_poses(robot, poses, motions):
    """保留前 15 个双臂姿态，逐点最小化训练运动上的平均重力预测方差。"""
    if len(poses) <= 30:
        return np.arange(len(poses))
    blocks = gravity_blocks(robot, poses)
    base = blocks[:15].reshape(15 * len(ARM_JOINTS), -1)
    _, singular, vt = np.linalg.svd(base, full_matrices=False)
    rank = np.count_nonzero(singular > singular[0] * 1e-10)
    if not rank:
        raise DyidError('静态姿态无重力信息')
    basis = vt[:rank].T / singular[:rank]

    def information(regressors):
        projected = regressors @ basis
        return projected.transpose(0, 2, 1) @ projected

    target = np.mean([information(gravity_blocks(robot, q)).mean(axis=0) for q in motions], axis=0)
    current = information(blocks[:15]).sum(axis=0)
    candidates = information(blocks[15:])
    selected = []
    for _ in range(15):
        score = np.einsum('nij,ji->n', np.linalg.inv(current + candidates), target)
        score[selected] = np.inf
        best = int(np.argmin(score))
        selected.append(best)
        current += candidates[best]
    return np.r_[np.arange(15), 15 + np.asarray(selected)]


def _geometry(robot):
    model = robot.model
    expected = []
    for side in ('left', 'right'):
        expected.extend(j for j in ARM_JOINTS if j.startswith(side))
        expected.extend([f'{side}_gripper', f'{side}_gripper_passive_joint'])
    if list(model.names)[1:] != expected or model.nq != model.nv:
        raise DyidError('双臂对称模型需要 Lite 的 14 个臂关节和 4 个夹爪关节')
    visual = pin.buildGeomFromUrdfString(model, robot.urdf_text, pin.GeometryType.VISUAL,
                                         package_dirs=robot.pkg_dirs)
    boxes = [[] for _ in expected]
    for obj in visual.geometryObjects:
        if obj.parentJoint == 0:
            continue
        obj.geometry.computeLocalAABB()
        box = obj.geometry.aabb_local
        corners = np.array(list(product(*zip(box.min_, box.max_))))
        boxes[obj.parentJoint - 1].extend(corners @ obj.placement.rotation.T + obj.placement.translation)
    if not all(boxes):
        raise DyidError('URDF 缺少连杆几何，无法约束质心和惯量')
    low = np.array([np.min(box, axis=0) for box in boxes])
    high = np.array([np.max(box, axis=0) for box in boxes])

    if not np.isfinite([low, high]).all() or np.any(high <= low):
        raise DyidError('连杆几何包围盒退化')
    data = model.createData()
    pin.forwardKinematics(model, data, pin.neutral(model))
    mirrors = []
    # 以机身 x=0 镜像，左右夹爪的主动指和从动指互换。下标从 0 开始。
    for left, right in enumerate([9, 10, 11, 12, 13, 14, 15, 17, 16]):
        transform = (data.oMi[right + 1].rotation.T @ np.diag([-1., 1., 1.])
                     @ data.oMi[left + 1].rotation)
        # URDF 轴角舍入约 1e-5 rad。先消除伪耦合，再投影回正交矩阵。
        u, _, vt = np.linalg.svd(np.where(abs(transform) < 5e-5, 0, transform))
        mirrors.append((left, right, u @ vt))
    return low, high, mirrors


def _static_fit(blocks, tau, low, high, mirrors):
    # 8 个角点上的正质量使质心在包围盒内。消元严格满足 m_R=m_L, h_R=T h_L。
    boxes = [np.array(list(product(*zip(lo, hi)))) for lo, hi in zip(low, high)]
    mapping = block_diag(*[np.vstack([np.ones(8), box.T]) for box in boxes])
    equal = np.zeros((4 * len(mirrors), len(mapping)))
    for left, right, transform in mirrors:
        rows = slice(4 * left, 4 * left + 4)
        equal[rows, rows] = block_diag(1., transform)
        equal[rows, 4 * right:4 * right + 4] = -np.eye(4)
    basis = null_space(equal @ mapping)
    design = blocks.reshape(-1, len(mapping)) @ mapping
    matrix = np.vstack((design, 0.5 * np.eye(mapping.shape[1])))
    target = np.r_[tau.ravel(), np.zeros(mapping.shape[1])]
    _, singular, vt = np.linalg.svd(matrix @ basis, full_matrices=False)
    basis = basis @ vt.T / singular
    # 白化后的最小二乘等价于在可行域内寻找离无约束解最近的点。
    center = (matrix @ basis).T @ target
    scale = np.linalg.norm(basis, axis=1)
    bounds = LinearConstraint(basis / scale[:, None], 0.001 / 8 / scale, np.inf)
    result = minimize(lambda x: 0.5 * np.sum((x - center)**2), center,
                      jac=lambda x: x - center, method='SLSQP', constraints=bounds,
                      options={'ftol': 1e-10, 'maxiter': 250})
    weights = basis @ result.x
    if not result.success or np.min(weights) < 0.001 / 8 - 1e-9:
        raise DyidError(f'静态对称约束求解失败: {result.message}')
    return (mapping @ weights).reshape(-1, 4)


def _moment_map(mirrors):
    # T diag(u_L) = diag(u_R) T，T 的非零元素连接的两个轴共用同一中心二阶矩。
    groups = np.arange(6 * len(mirrors))
    for left, right, transform in mirrors:
        for i, j in zip(*np.nonzero(abs(transform) > 1e-8)):
            groups[groups == groups[3 * right + i]] = groups[3 * left + j]
    keys, columns = np.unique(groups, return_inverse=True)
    return np.eye(len(keys))[columns]


def _dynamic_fit(robot, records, mass, com, low, high, mirrors):
    # 固定质量与质心，平行轴项并入基线。回归仅增加质心处对角惯量和每轴独立 B。
    base = np.concatenate([pin.Inertia(m, c, np.zeros((3, 3))).toDynamicParameters()
                           for m, c in zip(mass, com)])
    moments = _moment_map(mirrors)
    triangle = np.kron(np.eye(len(mass)), np.ones((3, 3)) - np.eye(3))
    tensor = triangle @ moments
    columns = (10 * np.arange(len(mass))[:, None] + [4, 6, 9]).ravel()
    limit = (mass[:, None] * (high - com) * (com - low)).ravel()
    upper = np.min(np.where(moments > 0, limit[:, None], np.inf), axis=0)
    data = robot.model.createData()
    indices = np.concatenate([np.tile(np.flatnonzero(r['active']), len(r['t'])) for r in records])
    counts = np.bincount(indices, minlength=len(ARM_JOINTS))
    if np.any(counts == 0):
        raise DyidError('训练集需覆盖双臂，可用 --mix-run 补充运动记录')
    matrix = np.zeros((len(indices), len(upper) + len(ARM_JOINTS)))
    target = np.empty(len(indices))
    row = 0
    for record in records:
        active = record['active']
        rows = np.asarray(robot.arm_v)[active]
        for q, v, a, tau in zip(record['q'], record['v'], record['a'], record['tau']):
            block = slice(row, row + len(rows))
            reg = pin.computeJointTorqueRegressor(robot.model, data, robot.q_from_list(q),
                                                   robot.q_from_list(v), robot.q_from_list(a))[rows]
            matrix[block, :len(upper)] = reg[:, columns] @ tensor
            matrix[block, len(upper):] = np.diag(v)[active]
            target[block] = tau[active] - reg @ base
            row += len(rows)
    scale = np.sqrt(counts[indices])
    bounds = np.r_[upper, np.full(len(ARM_JOINTS), np.inf)]
    fit = lsq_linear(matrix / scale[:, None], target / scale, bounds=(0, bounds),
                     method='bvls', tol=1e-12, max_iter=2000)
    if not fit.success:
        raise DyidError(f'惯量和阻尼求解失败: {fit.message}')
    x = np.clip(fit.x, 0, bounds)
    rms = np.sqrt(np.bincount(indices, weights=(matrix @ x - target)**2) / counts)
    diag = tensor @ x[:len(upper)]
    base[columns] += diag
    return dict(pi_I=base.reshape(-1, 10)[:, 4:].ravel(), diag=diag.reshape(-1, 3),
                rank_I=int(np.linalg.matrix_rank(matrix[:, :len(upper)])),
                n_train=sum(len(r['t']) for r in records), damping=x[len(upper):], rms=rms)


def _mechanical_model(urdf):
    # 采集批次间可能调整驱动力矩限制，建模只依赖机器人机械结构。
    root = ET.fromstring(urdf)
    for control in root.findall('ros2_control'):
        root.remove(control)
    return ET.canonicalize(ET.tostring(root), strip_text=True)


def identify_runs(robot, runs, lpf_hz):
    from .identify import FrictionResult, gravity_result

    if len(set(run.resolve() for run in runs)) != len(runs):
        raise DyidError('训练目录重复')
    for run in runs[1:]:
        if _mechanical_model((run / 'robot.urdf').read_text()) != _mechanical_model(robot.urdf_text):
            raise DyidError(f'{run}: 混合训练的 URDF 机械模型不一致')
    low, high, mirrors = _geometry(robot)
    statics = [read_table(run / 'statics.csv') for run in runs]
    poses, tau = [np.vstack([joint_matrix(s, key) for s in statics]) for key in ('q', 'tau')]
    if not len(poses) or not np.isfinite([poses, tau]).all():
        raise DyidError('静态训练数据为空或含非有限值')
    records = [r for run in runs for r in observations(run, run / 'dynamics.csv', lpf_hz, training=True)]
    motions = [r['q'][::max(1, len(r['q']) // 256)] for r in records]
    chosen = select_poses(robot, poses, motions)
    blocks = gravity_blocks(robot, poses[chosen])
    physical = _static_fit(blocks, tau[chosen], low, high, mirrors)
    mass = physical[:, 0]
    com = physical[:, 1:] / mass[:, None]
    grav = gravity_result(robot, blocks.reshape(-1, physical.size), tau[chosen].ravel(),
                          physical.ravel(), 'URDF 几何包围盒、刚体镜像约束')
    # schema 2 的每个一阶矩基都附带单位质量，实际质量为四项之和。
    grav.params = physical.copy().ravel()
    grav.params[::4] -= physical[:, 1:].sum(axis=1)
    grav.model_kind = 'static_friction_inertia'
    fit = _dynamic_fit(robot, records, mass, com, low, high, mirrors)
    fit['selected'] = chosen.tolist()
    fit['statics'] = (poses[chosen], tau[chosen])
    zeros = np.zeros(len(ARM_JOINTS))
    fric = FrictionResult(zeros, zeros, fit['damping'], fit['rms'], fit['n_train'])
    return grav, fric, fit
