"""个人网站 Workbench 的表头、SI 单位转换和显式训练/验证划分。"""

import csv
import json
import math
import os
from dataclasses import dataclass
from pathlib import Path
from xml.etree import ElementTree as ET

import numpy as np
from scipy.spatial.transform import Rotation

from . import Convention, DhRow, Frame, Joint, Kind, Model, Options, Sample, Tool

KINDS = {'fixed': Kind.FIXED, 'revolute': Kind.REVOLUTE, 'continuous': Kind.REVOLUTE, 'prismatic': Kind.PRISMATIC}
QUAT = ('qx', 'qy', 'qz', 'qw')
XYZ = ('px', 'py', 'pz')
FRAMES = {'tcp': Frame.TCP, 'flange': Frame.FLANGE}


def finite(value):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError('数值必须有限')
    return value


def fields(data, required, optional=()):
    missing = set(required).difference(data)
    extra = set(data).difference(required, optional)
    if missing or extra:
        raise ValueError(f'缺少字段 {sorted(missing)}，未知字段 {sorted(extra)}')


def read_json(path):
    def unique(pairs):
        result = {}
        for key, value in pairs:
            if key in result:
                raise ValueError(f'重复字段 {key}')
            result[key] = value
        return result
    return json.loads(Path(path).read_text(encoding='utf-8-sig'), object_pairs_hook=unique, parse_constant=finite)


def write_json(path, obj):
    Path(path).write_text(json.dumps(obj, ensure_ascii=False, allow_nan=False, indent=2) + '\n', encoding='utf-8')


def read_csv(path):
    with Path(path).open(encoding='utf-8-sig', newline='') as f:
        reader = csv.reader(line for line in f if line.strip() and not line.lstrip().startswith('#'))
        header = [s.strip() for s in next(reader, [])]
        if not header or not all(header) or len(set(header)) != len(header):
            raise ValueError(f'{path} 表头缺失、为空或重复')
        for i, row in enumerate(reader, 1):
            if len(row) != len(header):
                raise ValueError(f'{path} 数据行 {i} 列数不符')
            yield {key: cell.strip() for key, cell in zip(header, row)}


def units(spec):
    try:
        return ({'m': 1., 'mm': .001}[spec.get('length_unit', 'm')],
                {'rad': 1., 'deg': math.pi / 180}[spec.get('angle_unit', 'rad')])
    except KeyError as exc:
        raise ValueError('单位只接受 m/mm 和 rad/deg') from exc


def xyz_rpy(spec):
    fields(spec, [], ['xyz', 'rpy'])
    xyz, rpy = [np.asarray(spec.get(key, [0., 0., 0.]), dtype=float) for key in ('xyz', 'rpy')]
    if any(v.shape != (3,) or not np.isfinite(v).all() for v in (xyz, rpy)):
        raise ValueError('xyz、rpy 分别需要 3 个有限值')
    return xyz, rpy


def transform(spec):
    xyz, rpy = xyz_rpy(spec)
    t = np.eye(4)
    t[:3, :3] = Rotation.from_euler('xyz', rpy).as_matrix()
    t[:3, 3] = xyz
    return t


def dh_rows(path, spec):
    length, angle = units(spec)
    rows = []
    for r in read_csv(path):
        fields(r, ('joint', 'type', 'a', 'alpha', 'd', 'theta'), ('q_sign', 'q_min', 'q_max'))
        if r['type'] not in KINDS:
            raise ValueError(f"未知关节类型 {r['type']}")
        kind = KINDS[r['type']]
        unit = length if kind == Kind.PRISMATIC else angle
        if bool(r.get('q_min')) != bool(r.get('q_max')):
            raise ValueError('q_min、q_max 需成对给出')
        lo, hi = (finite(r['q_min']) * unit, finite(r['q_max']) * unit) if r.get('q_min') else (-math.inf, math.inf)
        joint = Joint(r['joint'], kind, finite(r.get('q_sign', '1')), lo, hi)
        rows.append(DhRow(joint, finite(r['a']) * length, finite(r['alpha']) * angle,
                          finite(r['d']) * length, finite(r['theta']) * angle))
    return rows


def load_model(spec, root='.'):
    """DH 表单位可转换。URDF、工具和固定变换始终用 m/rad。"""
    kind = spec['type']
    required = ['type', 'file']
    optional = ['tool']
    path = Path(root) / spec['file']
    tool = Tool(*xyz_rpy(spec.get('tool', {})))
    if kind == 'urdf':
        fields(spec, required + ['base', 'tip'], optional)
        return Model.urdf(path.read_text(encoding='utf-8-sig'), spec['base'], spec['tip'], tool)
    if kind not in ('dh', 'mdh'):
        raise ValueError('模型类型仅支持 dh、mdh、urdf')
    fields(spec, required, optional + ['base_transform', 'flange_transform', 'length_unit', 'angle_unit'])
    return Model.dh(Convention.DH if kind == 'dh' else Convention.MDH, dh_rows(path, spec), tool,
                    transform(spec.get('base_transform', {})), transform(spec.get('flange_transform', {})))


def options(settings):
    fields(settings, [], ['sigma_position', 'sigma_rotation', 'huber', 'rank_tolerance', 'max_condition', 'max_iterations'])
    opt = Options()
    for key, value in settings.items():
        if key == 'max_iterations':
            if type(value) is not int:
                raise ValueError('max_iterations 需要正整数')
            opt.max_iterations = value
        else:
            setattr(opt, key, finite(value))
    return opt


def select(model, selection, freeze=()):
    """精确参数名与参数组可混用。禁止拼写错误和意外重复。"""
    names = []
    if not isinstance(selection, list) or not isinstance(freeze, (list, tuple)):
        raise ValueError('parameters 和 freeze 应为列表')
    catalog = model.parameters
    for key in selection:
        group = [p.name for p in catalog if p.group == key]
        names.extend(group or [model.parameter(key).name])
    if len(names) != len(set(names)):
        raise ValueError('待估参数重复，请检查参数组')
    if len(set(freeze)) != len(freeze) or not set(freeze).issubset(names):
        raise ValueError('freeze 必须是待估参数的无重复子集')
    names = [name for name in names if name not in freeze]
    if not names:
        raise ValueError('至少需要一个待估参数')
    return names


def read_rotation(row):
    if any(k in row for k in QUAT) and not all(k in row for k in QUAT):
        raise ValueError('四元数表头不完整，顺序为 qx,qy,qz,qw')
    if not any(row.get(k) for k in QUAT):
        return None
    q = np.array([finite(row[k]) for k in QUAT])
    if np.linalg.norm(q) < 1e-12 or not np.isfinite(np.linalg.norm(q)):
        raise ValueError('四元数范数无效')
    return Rotation.from_quat(q).as_matrix()


def read_q(row, model, length, angle):
    q = [finite(row['q_' + j.name]) * (length if j.kind == Kind.PRISMATIC else angle) for j in model.joints]
    model.check_sample(q)
    return q


@dataclass
class Record:
    key: str
    split: str
    sample: Sample


def measurements(path, model, spec):
    length, angle = units(spec)
    samples, keys = [], set()
    columns = ['q_' + j.name for j in model.joints] + list(XYZ)
    for i, row in enumerate(read_csv(path), 1):
        fields(row, columns, [*QUAT, 'frame', 'weight', 'sample_id', 'split'])
        key = row.get('sample_id', str(i))
        if not key or key in keys:
            raise ValueError(f'空或重复的 sample_id {key}')
        keys.add(key)
        frame = row.get('frame', 'tcp')
        split = row.get('split', '')
        weight = finite(row.get('weight', 1.))
        if frame not in FRAMES or weight <= 0 or ('split' in row and split not in ('train', 'validation')):
            raise ValueError(f'{key} 的 frame、weight 或 split 无效')
        try:
            sample = Sample(read_q(row, model, length, angle), [finite(row[k]) * length for k in XYZ],
                            read_rotation(row), FRAMES[frame], weight)
        except ValueError as exc:
            raise ValueError(f'样本 {key} 无效，{exc}') from exc
        samples.append(Record(key, split, sample))
    if not samples:
        raise ValueError('没有测量')
    if not samples[0].split:
        # 延续网站的尾部 20%，同一构型的法兰与工具记录必须留在同一侧。
        unique = list(dict.fromkeys(tuple(s.sample.q) for s in samples))
        n = max(1, int(round(len(unique) * .2)))
        held = set(unique[-n:])
        for s in samples:
            s.split = 'validation' if tuple(s.sample.q) in held else 'train'
    a, b = [{tuple(s.sample.q) for s in samples if s.split == label} for label in ('train', 'validation')]
    if not a or not b or a & b:
        raise ValueError('需要独立的 train 与 validation 构型，两组不能重叠')
    return samples


def pivot_inputs(path, model, spec):
    length, angle = units(spec)
    flanges = []
    kinematics = model.compile() if model is not None else None
    for row in read_csv(path):
        if model is not None:
            fields(row, ['q_' + j.name for j in model.joints], ['sample_id'])
            flanges.append(kinematics.fk(read_q(row, model, length, angle), Frame.FLANGE))
        else:
            fields(row, [*XYZ, *QUAT], ['sample_id'])
            t = np.eye(4)
            r = read_rotation(row)
            if r is None:
                raise ValueError('触点标定需要完整的法兰朝向')
            t[:3, :3] = r
            t[:3, 3] = [finite(row[k]) * length for k in XYZ]
            flanges.append(t)
    return flanges


def urdf_rpy(r):
    """Rz Ry Rx。在俯仰为 ±π/2 时固定 yaw=0，避免丢掉近奇异的小量。"""
    cp = math.hypot(r[0, 0], r[1, 0])
    pitch = math.atan2(-r[2, 0], cp)
    if cp < 1e-12:
        return math.atan2(-r[1, 2], r[1, 1]), pitch, 0.
    return math.atan2(r[2, 1], r[2, 2]), pitch, math.atan2(r[1, 0], r[0, 0])


def _write_urdf(path, source, origins):
    # 保留链外分支和原有限位，只修正本次标定链。绝不修改输入模型。
    parser = ET.XMLParser(target=ET.TreeBuilder(insert_comments=True))
    tree = ET.parse(source, parser=parser)
    for joint in tree.getroot().findall('joint'):
        if joint.get('name') not in origins:
            continue
        t = origins[joint.get('name')]
        origin = joint.find('origin')
        if origin is None:
            origin = ET.SubElement(joint, 'origin')
        rpy = urdf_rpy(t[:3, :3])
        origin.set('xyz', ' '.join(format(v, '.17g') for v in t[:3, 3]))
        origin.set('rpy', ' '.join(format(v, '.17g') for v in rpy))
    for node in tree.iter():
        if node.tag not in ('mesh', 'texture'):
            continue
        name = node.get('filename', '')
        if name and '://' not in name and not Path(name).is_absolute():
            node.set('filename', os.path.relpath(source.parent / name, path.parent))
    tree.write(path, encoding='utf-8', xml_declaration=True)


def _write_dh(path, rows, values):
    with path.open('w', encoding='utf-8', newline='') as f:
        writer = csv.writer(f, lineterminator='\n')
        writer.writerow(['joint', 'type', 'a', 'alpha', 'd', 'theta', 'q_sign', 'q_min', 'q_max'])
        for row in rows:
            j = row.joint
            name = j.name + '.'
            a, alpha, d = (getattr(row, key) + values.get(name + key, 0) for key in ('a', 'alpha', 'd'))
            theta = row.theta
            if j.kind == Kind.PRISMATIC:
                d += values.get(name + 'zero', 0)
            elif j.kind == Kind.REVOLUTE:
                theta += values.get(name + 'zero', 0)
            writer.writerow([j.name, j.kind.name.lower(), a, alpha, d, theta, j.sign,
                             j.lower if np.isfinite(j.lower) else '', j.upper if np.isfinite(j.upper) else ''])


def export_model(spec, root, model, corrections, out):
    """输出完整模型。工具单列，关节零偏只合入一次。"""
    src = Path(root) / spec['file']
    dest = Path(out)
    target = {key: value for key, value in spec.items() if key not in ('length_unit', 'angle_unit')}
    target['file'] = 'calibrated.urdf' if spec['type'] == 'urdf' else 'calibrated.csv'
    path = dest / target['file']
    if path.exists() or (dest / 'model.json').exists():
        raise FileExistsError('输出文件已存在，请换用新目录')
    k = model.compile(corrections)
    if spec['type'] == 'urdf':
        original = model.compile().origins
        changed = {key: t for key, t in k.origins.items() if not np.array_equal(t, original[key])}
        _write_urdf(path, src, changed)
    else:
        _write_dh(path, dh_rows(src, spec), corrections)
    target['tool'] = {'xyz': k.tool[:3, 3].tolist(), 'rpy': list(urdf_rpy(k.tool[:3, :3]))}
    write_json(dest / 'model.json', target)
    return load_model(target, dest)
