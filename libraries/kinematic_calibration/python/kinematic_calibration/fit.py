"""辨识、分组统计和模型回读。验证集只在求解结束后使用。"""

import csv
import math
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from . import Frame, calibrate_pivot, identify, tool_from_points
from .report import write_report
from .io import (export_model, fields, load_model, measurements, options, pivot_inputs,
                 read_json, select, write_json)


def errors(kinematics, records):
    rows = []
    for record in records:
        s = record.sample
        t = kinematics.fk(s.q, s.frame)
        dp = float(np.linalg.norm(t[:3, 3] - s.position))
        dr = None if s.rotation is None else float(Rotation.from_matrix(t[:3, :3] @ s.rotation.T).magnitude())
        rows.append((dp, dr))
    return rows


def statistics(values):
    values = np.asarray([v for v in values if v is not None])
    if not values.size:
        return None
    return {'count': len(values), 'rmse': float(np.sqrt(np.mean(values ** 2))), 'mean': float(np.mean(values)),
            'p95': float(np.percentile(values, 95)), 'max': float(np.max(values))}


def metrics(records, rows):
    def summarize(indices):
        return {'position_m': statistics([rows[i][0] for i in indices]),
                'rotation_rad': statistics([rows[i][1] for i in indices])}

    result = {}
    for split in ('train', 'validation'):
        ids = [i for i, r in enumerate(records) if r.split == split]
        result[split] = summarize(ids)
        for frame in (Frame.FLANGE, Frame.TCP):
            subset = [i for i in ids if records[i].sample.frame == frame]
            if subset:
                result[split][frame.name.lower()] = summarize(subset)
    return result


def diagnostics(d, names):
    return {'rank': d.rank, 'columns': len(names), 'condition': d.condition if math.isfinite(d.condition) else None,
            'singular_values': d.singular_values.tolist(), 'weakest_scaled': dict(zip(names, d.weakest.tolist())),
            'nullspace_scaled': [dict(zip(names, v.tolist())) for v in d.nullspace.T],
            'downweighted': d.downweighted}


def explain(status, diag, train):
    weak = sorted(diag['weakest_scaled'].items(), key=lambda kv: -abs(kv[1]))
    combination = ' '.join(f'{v:+.3f}·{name}' for name, v in weak if abs(v) > 0.05)
    if status in ('rank_deficient', 'ill_conditioned'):
        help_text = f'最弱参数组合（按 scale 缩放）为 {combination}。'
        if not any(s.frame == Frame.TCP and s.rotation is not None for s in train):
            help_text += '没有 TCP 姿态，固定工具旋转或补测完整姿态。'
        if not any(s.frame == Frame.FLANGE for s in train):
            help_text += '可补测独立法兰位姿，或固定末轴零偏与工具平移能吸收的末段尺寸。'
        return help_text + '检查重复尺寸与平行轴，增加覆盖不同方向的构型。'
    if status == 'bound_reached':
        return '估计值触及边界，请先核对单位、关节符号和名义参数。'
    return '求解未收敛，请核对基座、末端、关节顺序和测量。'


def fit(model, records, names, settings):
    train = [r.sample for r in records if r.split == 'train']
    fit_result = identify(model, train, names, settings)
    diag = diagnostics(fit_result.diagnostics, names)
    before = errors(model.compile(), records)
    result = {
        'accepted': fit_result.accepted, 'status': fit_result.status,
        'iterations': fit_result.iterations, 'cost_before': fit_result.initial_cost, 'cost_after': fit_result.final_cost,
        'step_infinity': fit_result.step_infinity, 'predicted_decrease': fit_result.predicted_decrease,
        'diagnostics': diag, 'before': metrics(records, before),
    }
    if not fit_result.accepted:
        result['reason'] = explain(fit_result.status, diag, train)
        return result, before, []
    values = fit_result.corrections
    std = fit_result.diagnostics.standard_errors
    result['parameters'] = []
    for i, name in enumerate(names):
        p = model.parameter(name)
        result['parameters'].append({'name': name, 'group': p.group, 'unit': p.unit, 'nominal': p.nominal,
                                     'delta': values[name], 'calibrated': p.nominal + values[name], 'scale': p.scale,
                                     'stddev': float(std[i]) if std.size else None})
    after = errors(model.compile(values), records)
    result['corrections'] = values
    result['after'] = metrics(records, after)
    result['validation_improved'] = {}
    for key in ('position_m', 'rotation_rad'):
        new = result['after']['validation'][key]
        if new:
            result['validation_improved'][key] = new['rmse'] < result['before']['validation'][key]['rmse']
    return result, before, after


def _write_errors(path, records, before, after):
    with path.open('w', encoding='utf-8', newline='') as stream:
        writer = csv.writer(stream, lineterminator='\n')
        writer.writerow(['sample_id', 'split', 'frame', 'before_m', 'before_rad', 'after_m', 'after_rad'])
        for i, record in enumerate(records):
            writer.writerow([record.key, record.split, record.sample.frame.name.lower(), *before[i], *(after[i] if after else ('', ''))])


def run_fit(config, root, out):
    fields(config, ['model', 'measurements', 'parameters'], ['options', 'freeze', 'length_unit', 'angle_unit'])
    model = load_model(config['model'], root)
    records = measurements(Path(root) / config['measurements'], model, config)
    names = select(model, config['parameters'], config.get('freeze', ()))
    settings = options(config.get('options', {}))
    result, before, after = fit(model, records, names, settings)
    result['config'] = config
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    _write_errors(out / 'residuals.csv', records, before, after)
    if result['accepted']:
        corrected = export_model(config['model'], root, model, result['corrections'], out)
        original, restored = model.compile(result['corrections']), corrected.compile()
        # 覆盖所有构型与两个 frame。防止模型副本写错坐标、角度单位或重复补零。
        difference = max(np.max(abs(original.fk(r.sample.q, f) - restored.fk(r.sample.q, f)))
                         for r in records for f in (Frame.FLANGE, Frame.TCP))
        if not difference < 1e-9:
            raise ValueError(f'导出模型回读不一致，最大齐次矩阵差 {difference}')
        result['max_export_difference'] = float(difference)
    write_json(out / 'report.json', result)
    write_report(out, result)
    return result


def run_pivot(config, root, out):
    fields(config, ['measurements'], ['model', 'options', 'length_unit', 'angle_unit', 'x_point', 'xy_point'])
    model = load_model(config['model'], root) if 'model' in config else None
    flanges = pivot_inputs(Path(root) / config['measurements'], model, config)
    p = calibrate_pivot(flanges, options(config.get('options', {})))
    result = {'translation_m': p.translation.tolist(), 'center_m': p.center.tolist(), 'rms_m': p.rms,
              'samples': len(flanges), 'diagnostics': diagnostics(p.diagnostics, ['tx', 'ty', 'tz', 'cx', 'cy', 'cz'])}
    if 'x_point' in config or 'xy_point' in config:
        result['tool'] = tool_from_points(p.translation, config['x_point'], config['xy_point']).tolist()
    out = Path(out)
    out.mkdir(parents=True, exist_ok=False)
    write_json(out / 'pivot.json', result)
    return result


def inspect_model(path):
    path = Path(path)
    spec = read_json(path)
    model = load_model(spec.get('model', spec), path.parent)
    k = model.compile()
    return {'joints': [j.name for j in model.joints], 'parameters': [
        {'name': p.name, 'group': p.group, 'unit': p.unit, 'nominal': p.nominal, 'bound': p.bound}
        for p in model.parameters], 'space_screws': k.screws.tolist(), 'M': k.home.tolist(), 'tool': k.tool.tolist()}
