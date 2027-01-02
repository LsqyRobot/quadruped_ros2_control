"""集成回归。不启动 ROS、OCS2、MuJoCo 或网站。"""

import copy
import csv
import tempfile
import unittest
from pathlib import Path

import numpy as np
from scipy.spatial.transform import Rotation

from kinematic_calibration import Frame, Model, Options, Sample, calibrate_pivot, identify
from kinematic_calibration.design import run_design
from kinematic_calibration.fit import inspect_model, run_fit, run_pivot
from kinematic_calibration.io import (dh_rows, export_model, load_model, measurements,
                                     read_json, select, transform, urdf_rpy)

DATA = Path(__file__).resolve().parents[1] / 'examples'


class InterfaceTest(unittest.TestCase):
    def setUp(self):
        tmp = tempfile.TemporaryDirectory()
        self.addCleanup(tmp.cleanup)
        self.work = Path(tmp.name)
        self.config = read_json(DATA / 'fit_urdf.json')
        self.model = load_model(self.config['model'], DATA)
        self.records = measurements(DATA / 'irb120_samples.csv', self.model, {})
        self.train = [s.sample for s in self.records if s.split == 'train']
        self.names = select(self.model, self.config['parameters'])

    def test_mujoco_measurements_all_models(self):
        paths = []
        for kind in ('urdf', 'dh', 'mdh'):
            out = self.work / kind
            config = read_json(DATA / f'fit_{kind}.json')
            report = run_fit(config, DATA, out)
            self.assertTrue(report['accepted'])
            self.assertEqual(report['diagnostics']['rank'], 17)
            self.assertLess(report['max_export_difference'], 1.e-12)
            self.assertGreaterEqual(report['diagnostics']['downweighted'], 6)
            self.assertEqual(report['before']['train']['position_m']['count'], 120)
            val = report['after']['validation']
            self.assertEqual(val['rotation_rad']['count'], 40)
            self.assertLess(val['position_m']['rmse'], .00015)
            self.assertLess(val['rotation_rad']['rmse'], .0003)
            k = load_model(read_json(out / 'model.json'), out).compile()
            paths.append([k.fk(s.sample.q) for s in self.records])
            self.assertEqual(len(inspect_model(out / 'model.json')['joints']), 6)
            self.assertIn('运动学标定', (out / 'index.html').read_text(encoding='utf-8'))
            with self.assertRaises(FileExistsError):
                run_fit(config, DATA, out)
        for path in paths[1:]:
            np.testing.assert_allclose(path, paths[0], atol=1e-10)

    def test_validation_does_not_enter_solver(self):
        a = run_fit(self.config, DATA, self.work / 'a')
        config = copy.deepcopy(self.config)
        path = self.work / 'other.csv'
        with (DATA / 'irb120_samples.csv').open() as stream:
            rows = list(csv.reader(stream))
        idx = rows[0].index('px')
        for row in rows[1:]:
            if row[1] == 'validation':
                row[idx] = str(float(row[idx]) + .8)
        with path.open('w', newline='') as f:
            csv.writer(f).writerows(rows)
        config['measurements'] = str(path)
        b = run_fit(config, DATA, self.work / 'b')
        self.assertEqual(a['corrections'], b['corrections'])
        self.assertGreater(b['after']['validation']['position_m']['rmse'], .7)

    def test_huber_vs_least_squares(self):
        options = Options()
        options.sigma_position, options.sigma_rotation = .00005, .00012
        scores = []
        for delta in (0, 3.5):
            options.huber = delta
            fit = identify(self.model, self.train, self.names, options)
            self.assertTrue(fit.accepted)
            k = self.model.compile(fit.corrections)
            scores.append(np.mean([np.linalg.norm(k.fk(s.sample.q)[:3, 3] - s.sample.position)**2
                                   for s in self.records if s.split == 'validation'])**.5)
        self.assertLess(scores[1], .65 * scores[0])

    def test_four_point_pivot_and_orientation(self):
        fit = run_pivot(read_json(DATA / 'pivot.json'), DATA, self.work / 'out')
        np.testing.assert_allclose(fit['translation_m'], [.032, -.018, .145], atol=1.e-12)
        np.testing.assert_allclose(fit['center_m'], [.44, .12, .42], atol=1.e-12)
        np.testing.assert_allclose(np.array(fit['tool'])[:3, 0], [0, 1, 0], atol=1.e-12)
        with self.assertRaises(ValueError):
            calibrate_pivot([transform({'rpy': [0, 0, a]}) for a in range(5)])

    def test_pivot_robust_to_one_bad_contact(self):
        t, c = np.array([.04, -.07, .19]), np.array([.44, 0., .48])
        poses = []
        for r in Rotation.random(24, random_state=8).as_matrix():
            g = np.eye(4)
            g[:3, :3], g[:3, 3] = r, c - r @ t
            poses.append(g)
        poses[3][0, 3] += .02
        fit = calibrate_pivot(poses)
        self.assertLess(np.linalg.norm(fit.translation - t), 4.e-5)
        self.assertEqual(fit.diagnostics.downweighted, 1)
        self.assertGreater(fit.rms, .003)  # 原始 RMS 必须保留坏点

    def test_tip_only_gauge_and_explicit_fix(self):
        tcp = [s for s in self.train if s.frame == Frame.TCP]
        gauge = identify(self.model, tcp, self.names)
        self.assertEqual(gauge.status, 'rank_deficient')
        self.assertEqual(gauge.diagnostics.rank, 15)
        null = gauge.diagnostics.nullspace
        self.assertEqual(null.shape, (17, 2))
        np.testing.assert_allclose(null.T @ null, np.eye(2), atol=1e-12)
        scales = np.array([self.model.parameter(key).scale for key in self.names])
        for sample in tcp:
            j = self.model.compile().jacobian(sample.q, self.names)
            np.testing.assert_allclose((j * scales) @ null, 0., atol=1e-11)
        self.assertFalse(gauge.corrections)
        selected = select(self.model, self.config['parameters'], ['joint_6.zero', 'joint_6.origin_length'])
        limited = identify(self.model, tcp, selected)
        self.assertTrue(limited.accepted)
        self.assertEqual(limited.diagnostics.rank, 15)

    def test_refuses_bad_masks_and_emits_diagnostics(self):
        config = copy.deepcopy(self.config)
        config['parameters'] += ['joint_3.origin_z']
        report = run_fit(config, DATA, self.work / 'bad')
        self.assertEqual(report['status'], 'rank_deficient')
        self.assertIn('joint_3.origin_', report['reason'])
        self.assertFalse((self.work / 'bad/model.json').exists())
        self.assertTrue((self.work / 'bad/index.html').exists())
        for mask in (['typo'], ['zero', 'joint_1.zero'], []):
            with self.assertRaises(ValueError):
                select(self.model, mask)
        with self.assertRaises(ValueError):
            select(self.model, ['length'], ['joint_1.zero'])

    def test_position_only_and_signed_quaternions(self):
        params = {'joint_2.zero': .003, 'joint_4.origin_length': .0015, 'tool.x': -.004}
        k = self.model.compile(params)
        samples = [Sample(s.q, k.fk(s.q)[:3, 3]) for s in self.train]
        fit = identify(self.model, samples, list(params))
        self.assertTrue(fit.accepted)
        for name, value in params.items():
            self.assertAlmostEqual(value, fit.corrections[name], places=9)
        self.assertFalse(identify(self.model, samples, ['tool.pitch']).accepted)
        self.assertFalse(identify(self.model, [samples[0]] * 30, self.names).accepted)
        with (DATA / 'irb120_samples.csv').open() as f:
            rows = list(csv.reader(f))
        for row in rows[1::2]:
            row[-4:] = [str(-float(x)) for x in row[-4:]]
        with (self.work / 'neg.csv').open('w', newline='') as f:
            csv.writer(f).writerows(rows)
        signed = measurements(self.work / 'neg.csv', self.model, {})
        for a, b in zip(self.records, signed):
            np.testing.assert_allclose(a.sample.rotation, b.sample.rotation)

    def test_mixed_prismatic_units_and_named_columns(self):
        path = self.work / 'arm.csv'
        path.write_text('joint,type,a,alpha,d,theta,q_sign,q_min,q_max\n'
                        'spin,revolute,200,90,50,30,-1,-180,180\n'
                        'slide,prismatic,30,0,40,0,-1,-200,200\n')
        spec = {'type': 'dh', 'file': path.name, 'length_unit': 'mm', 'angle_unit': 'deg'}
        model = load_model(spec, self.work)
        self.assertAlmostEqual(dh_rows(path, spec)[0].a, .2)
        data = self.work / 'readings.csv'
        data.write_text('# comments are ignored\npz,q_slide,px,py,q_spin\n220,20,320,15,90\n0,0,0,0,0\n')
        sample = measurements(data, model, spec)[0].sample
        np.testing.assert_allclose(sample.position, [.32, .015, .22])
        np.testing.assert_allclose(sample.q, [np.pi/2, .02])
        self.assertIsNone(sample.rotation)
        params = {'spin.zero': .02, 'slide.zero': .003, 'spin.a': -.002}
        restored = export_model(spec, self.work, model, params, self.work)
        np.testing.assert_allclose(restored.compile().fk(sample.q), model.compile(params).fk(sample.q), atol=1e-12)
        with self.assertRaises(ValueError):
            model.check_sample([.2, .21])

    def test_select_measurements_without_using_validation(self):
        out = self.work / 'select'
        design = run_design(self.config, DATA, 12, out)
        self.assertTrue(design['accepted'])
        self.assertEqual(design['candidates'], 120)
        self.assertGreater(design['selected']['log_det'], design['first']['log_det'])
        with (out / 'selected.csv').open() as stream:
            chosen = [row['sample_id'] for row in csv.DictReader(stream)]
        self.assertEqual(len(set(chosen)), 12)
        self.assertTrue(all(key.startswith('train_') for key in chosen))
        too_few = run_design(self.config, DATA, 2, self.work / 'few')
        self.assertFalse(too_few['accepted'])
        self.assertLessEqual(too_few['selected']['rank'], 12)

    def test_candidate_design_only_reads_joints(self):
        config = copy.deepcopy(self.config)
        del config['measurements']
        config['candidates'] = str(self.work / 'q_only.csv')
        config['parameters'] = ['zero', 'tool-rotation']
        with Path(config['candidates']).open('w', newline='') as f:
            w = csv.writer(f)
            w.writerow(['mode', *['q_' + joint.name for joint in self.model.joints]])
            for sample in self.train:
                w.writerow(['position', *sample.q])
        design = run_design(config, DATA, 20, self.work / 'qonly')
        self.assertFalse(design['accepted'])
        self.assertLessEqual(design['all']['rank'], 6)

    def test_random_seven_axis_poe_vs_direct_and_restored_urdf(self):
        rng = np.random.default_rng(341)
        chain, links = [], ['<link name="l0"/>']
        origins, axes, values = [], [], {}
        for i in range(7):
            links.append(f'<link name="l{i+1}"/>')
            name = f'axis{i}'
            origin = rng.uniform(-.3, .3, 6)
            origins.append(origin)
            axis = rng.normal(size=3)
            axis /= np.linalg.norm(axis)
            axes.append(axis)
            xyz, rpy, vec = [' '.join(map(str, v)) for v in (origin[:3], origin[3:], axis)]
            kind = 'prismatic' if i == 3 else 'revolute'
            chain.append(f'<joint name="{name}" type="{kind}"><parent link="l{i}"/><child link="l{i+1}"/>'
                         f'<origin xyz="{xyz}" rpy="{rpy}"/><axis xyz="{vec}"/></joint>')
            values[name + '.zero'] = rng.normal(0., .002)
        values['axis2.origin_x'] = .001
        values['axis5.origin_y'] = -.0015
        values['tool.z'] = .002
        path = self.work / 'seven.urdf'
        path.write_text('<robot name="seven">' + ''.join(links + chain) + '</robot>')
        spec = {'file': path.name, 'type': 'urdf', 'base': 'l0', 'tip': 'l7'}
        model = load_model(spec, self.work)
        samples = []
        for q in rng.uniform(-1, 1, (80, 7)):
            q[3] *= .12
            t = np.eye(4)
            for i, (axis, origin) in enumerate(zip(axes, origins)):
                p = origin[:3] + [values.get(f'axis{i}.origin_' + key, 0.) for key in 'xyz']
                t = t @ transform({'xyz': p, 'rpy': origin[3:]})
                u = q[i] + values[f'axis{i}.zero']
                if i == 3:
                    t[:3, 3] += t[:3, :3] @ (axis * u)
                else:
                    t[:3, :3] = t[:3, :3] @ Rotation.from_rotvec(axis * u).as_matrix()
            t[:3, 3] += t[:3, 2] * values['tool.z']
            samples.append(Sample(q, t[:3, 3], t[:3, :3]))
        fit = identify(model, samples[:60], list(values))
        self.assertTrue(fit.accepted)
        restored = export_model(spec, self.work, model, fit.corrections, self.work).compile()
        for key, value in values.items():
            self.assertAlmostEqual(fit.corrections[key], value, places=8)
        for sample in samples[60:]:
            t = restored.fk(sample.q, Frame.TCP)
            np.testing.assert_allclose(t[:3, 3], sample.position, atol=1.e-9)
            np.testing.assert_allclose(t[:3, :3], sample.rotation, atol=1.e-9)

    def test_bad_csv_and_split(self):
        header = 'joint,type,a,alpha,d,theta\nj,revolute,1,0,0,0\n'
        (self.work / 'one.csv').write_text(header)
        model = load_model({'type': 'dh', 'file': 'one.csv'}, self.work)
        for bad in ('q_j,px,py,pz,px\n0,1,2,3,4', 'q_j,px,py,pz\nnan,0,0,0', 'q_j,px,py,pz,weight\n0,0,0,0,-1',
                    'q_j,px,py,pz,qx\n0,0,0,0,1', 'q_j,px,py,pz,qx,qy,qz,qw\n0,0,0,0,0,0,0,0',
                    'q_j,px,py,pz,split\n0,0,0,0,train\n0,0,0,0,validation', 'q_j,px,py,pz\n0,1,2'):
            path = self.work / 'bad.csv'
            path.write_text(bad)
            with self.assertRaises(ValueError, msg=bad):
                measurements(path, model, {})
        for text in ('{"a":1,"a":2}', '{"b":NaN}'):
            path.write_text(text)
            with self.assertRaises(ValueError):
                read_json(path)

    def test_tool_at_gimbal_lock_uses_rotation_vector(self):
        spec = copy.deepcopy(self.config['model'])
        spec['tool']['rpy'] = [.2, np.pi/2, .3]
        model = load_model(spec, DATA)
        expected = np.array([.024, -.035, .044])
        correction = Rotation.from_rotvec(expected).as_matrix()
        nominal = model.compile()
        samples = []
        for row in self.train[::4]:
            flange = nominal.fk(row.q, Frame.FLANGE)
            target = flange[:3, :3] @ correction @ nominal.tool[:3, :3]
            samples.append(Sample(row.q, nominal.fk(row.q)[:3, 3], target))
        euler = identify(model, samples, select(model, ['tool-rotation']))
        self.assertEqual(euler.status, 'rank_deficient')
        rotvec = identify(model, samples, select(model, ['tool-rotvec']))
        self.assertTrue(rotvec.accepted)
        np.testing.assert_allclose([rotvec.corrections[f'tool.r{c}'] for c in 'xyz'], expected, atol=1e-9)
        k = export_model(spec, DATA, model, rotvec.corrections, self.work).compile()
        for s in samples:
            np.testing.assert_allclose(k.fk(s.q)[:3, :3], s.rotation, atol=1e-9)

    def test_urdf_topology_and_rpy(self):
        xml = (DATA / 'irb120.urdf').read_text(encoding='utf-8')
        for bad in (xml.replace('axis xyz="0 0 1"', 'axis xyz="0 0 0"', 1),
                    xml.replace('link name="link_5"', 'link name="link_4"'),
                    xml.replace('parent link="link_1"', 'parent link="link_2"'),
                    xml.replace('type="revolute"', 'type="floating"', 1),
                    xml.replace('xyz="0 0 0"', 'xyz="0 inf 0"', 1),
                    xml.replace('xyz="0 0 0"', 'xyz="0 0 0 junk"', 1),
                    '<robot/>', 'unfinished'):
            with self.assertRaises(ValueError, msg=bad[:60]):
                Model.urdf(bad, 'base_link', 'tool0')
        for pitch in (-np.pi/2, 1., np.pi/2):
            r = Rotation.from_euler('xyz', [.75, pitch, -.31]).as_matrix()
            np.testing.assert_allclose(Rotation.from_euler('xyz', urdf_rpy(r)).as_matrix(), r, atol=1e-12)


if __name__ == '__main__':
    unittest.main()
