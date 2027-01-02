"""采集前按 D 最优准则，从用户审核过的候选构型中选择测量。"""

import csv
from pathlib import Path

import numpy as np

from .io import (FRAMES, QUAT, XYZ, fields, finite, load_model, options, read_csv,
                 read_q, select, units, write_json)


def choose(blocks, count):
    """逐次最大化 log det(F + J_i^T J_i)。F 的小对角项只用于前几步排序。"""
    blocks = np.asarray(blocks, dtype=float)
    if blocks.ndim != 3 or not np.isfinite(blocks).all() or not 1 <= count <= len(blocks):
        raise ValueError('候选矩阵无效或选点数超出范围')
    n, rows, cols = blocks.shape
    flat = blocks.reshape(-1, cols)
    ridge = max(np.linalg.norm(flat, 'fro')**2 / max(1, n * cols), 1.) * 1.e-9
    info = ridge * np.eye(cols)
    selected = []
    for _ in range(count):
        # 行列式引理使每组只需计算 6×6 行列式，不显式求逆。
        whitened = np.linalg.solve(np.linalg.cholesky(info), flat.T).T.reshape(blocks.shape)
        _, gain = np.linalg.slogdet(np.eye(rows) + whitened @ whitened.transpose(0, 2, 1))
        gain[selected] = -np.inf
        i = int(np.argmax(gain))
        selected.append(i)
        info += blocks[i].T @ blocks[i]
    return selected


def spectrum(blocks, opt):
    j = blocks.reshape(-1, blocks.shape[-1])
    # 在原始测量矩阵上验秩，排序用的 ridge 不会抬高秩。
    s = np.linalg.svd(j, compute_uv=False)
    rank = int(np.count_nonzero(s > max(np.sqrt(np.finfo(float).eps), opt.rank_tolerance * s[0])))
    full = rank == j.shape[1]
    return {'rank': rank, 'condition': float(s[0] / s[-1]) if full else None,
            'log_det': float(2 * np.log(s).sum()) if full else None}


def run_design(config, root, count, out):
    # 已采数据也可用于复核选点，但只允许显式训练行，且不使用测得的位置或姿态值。
    source = 'candidates' if 'candidates' in config else 'measurements'
    fields(config, ['model', source, 'parameters'], ['options', 'freeze', 'length_unit', 'angle_unit'])
    model = load_model(config['model'], root)
    names = select(model, config['parameters'], config.get('freeze', ()))
    opt = options(config.get('options', {}))
    if not (opt.sigma_position > 0 and opt.sigma_rotation > 0 and 0 < opt.rank_tolerance < 1 and opt.max_condition >= 1):
        raise ValueError('检查测量标准差、秩阈值和条件数上限')
    length, angle = units(config)
    scales = np.array([model.parameter(key).scale for key in names])
    keys = ['q_' + joint.name for joint in model.joints]
    kine = model.compile()
    ids, records, blocks = set(), [], []
    for index, row in enumerate(read_csv(Path(root) / config[source])):
        if source == 'measurements':
            fields(row, keys + ['split', *XYZ], ['weight', 'sample_id', 'frame', *QUAT])
            if row['split'] == 'validation':
                continue
            if row['split'] != 'train' or sum(bool(row.get(k)) for k in QUAT) not in (0, 4):
                raise ValueError('需要显式 train/validation 和完整的可选四元数')
            mode = 'pose' if row.get('qw') else 'position'
        else:
            fields(row, keys, ['weight', 'sample_id', 'frame', 'mode'])
            mode = row.get('mode', 'pose')
        key = row.get('sample_id', str(index + 1))
        frame = row.get('frame', 'tcp')
        weight = finite(row.get('weight', 1.))
        if not key or key in ids or frame not in FRAMES or mode not in ('pose', 'position') or weight <= 0:
            raise ValueError(f'候选测量 {key} 无效')
        ids.add(key)
        q = read_q(row, model, length, angle)
        j = kine.jacobian(q, names, FRAMES[frame]) * scales * np.sqrt(weight)
        j[:3] /= opt.sigma_position
        j[3:] *= 1 / opt.sigma_rotation if mode == 'pose' else 0
        blocks.append(j)
        records.append([key, frame, mode, *q])
    blocks = np.asarray(blocks)
    selected = choose(blocks, count)
    result = {'parameters': names, 'count': count, 'candidates': len(blocks),
              'all': spectrum(blocks, opt), 'first': spectrum(blocks[:count], opt),
              'selected': spectrum(blocks[selected], opt)}
    condition = result['selected']['condition']
    result['accepted'] = condition is not None and condition <= opt.max_condition
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    write_json(out / 'design.json', result)
    with (out / 'selected.csv').open('w', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['sample_id', 'frame', 'mode', *keys])
        writer.writerows(records[i] for i in selected)
    return result
