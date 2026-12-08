"""冒烟测试：有样例日志就跑真实断言，没有就跳过"""
import json
import os
import sys
import tempfile
import unittest

import numpy as np

sys.path.insert(0, os.path.join(os.path.dirname(__file__), '..', 'src'))

from smarttune import analyze, report, VERSION  # noqa: E402
from smarttune.cli import main  # noqa: E402

SAMPLE = os.environ.get('SMARTTUNE_LOG', '')


class TestUnit(unittest.TestCase):
    def test_version(self):
        self.assertRegex(VERSION, r'^\d+\.\d+\.\d+$')

    def test_coherence(self):
        import numpy as np
        fs = 10.0
        t = np.arange(0, 60, 1 / fs)
        x = np.sin(2 * np.pi * 1.0 * t)
        f, g = analyze.csd(x, 2 * x + 0.01 * np.random.randn(len(t)), fs)
        i = int(np.argmin(np.abs(f - 1.0)))          # 取 1 Hz 附近的频点
        self.assertGreater(float(g[i]), 0.9)

    def test_step_response_synthetic(self):
        import numpy as np
        from smarttune import analyze as A
        fs = 10.0
        t = np.arange(0, 20, 1 / fs)
        des = np.where(t >= 5, 40.0, 0.0)
        act = np.where(t >= 5, 40.0 * (1 - np.exp(-(t - 5) / 0.25)), 0.0)
        rate = dict(t=t, fs=fs, rdes=des, r=act, pdes=np.zeros_like(t), p=np.zeros_like(t))
        out = A.step_response(None, rate)
        self.assertEqual(len(out['segments']), 1)
        g = out['segments'][0]
        self.assertEqual(g['axis'], 'roll')
        self.assertGreater(g['amp'], 30)
        self.assertLess(g['overshoot'], 5)
        self.assertIsNotNone(g['rise'])

    def test_delay_estimate(self):
        import numpy as np
        from smarttune import analyze as A
        fs = 10.0
        t = np.arange(0, 300, 1 / fs)
        rng = np.random.default_rng(0)
        raw = rng.standard_normal(len(t))
        # 简单低通，做成 0.5-3 Hz 的激励
        b = np.zeros_like(raw); a = 0.0
        for i, v in enumerate(raw):
            a += 0.05 * (v - a); b[i] = a
        des = b
        delay_s = 0.05
        act = np.interp(t - delay_s, t, des)      # 纯延迟 50 ms
        rate = dict(t=t, fs=fs, rdes=des, r=act, pdes=des, p=act)
        class FakeLog:
            parm = {'ATC_RAT_RLL_FLTT': 0.0, 'ATC_RAT_PIT_FLTT': 0.0}
        out = A.delay_analysis(FakeLog(), rate)
        self.assertAlmostEqual(out['roll']['delay_ms'], 50, delta=15)

    def test_pmdocs_parse(self):
        import os, tempfile
        from smarttune import pmdocs
        xml = ('<?xml version="1.0"?><!-- Generated from git tag Copter-4.7.2 -->'
               '<paramfile><vehicles><parameters name="ArduCopter">'
               '<param humanName="hover" name="ArduCopter:MOT_THST_HOVER" documentation="hover thr">'
               '<field name="Default">0.35</field><field name="Range">0.1 0.8</field>'
               '<field name="Units">x</field></param>'
               '</parameters></vehicles></paramfile>')
        f = tempfile.NamedTemporaryFile('w', suffix='.xml', delete=False, encoding='utf-8')
        f.write(xml); f.close()
        try:
            docs = pmdocs.parse(f.name)
            self.assertAlmostEqual(docs['MOT_THST_HOVER']['default'], 0.35)
            self.assertAlmostEqual(docs['MOT_THST_HOVER']['rmin'], 0.1)
            self.assertAlmostEqual(docs['MOT_THST_HOVER']['rmax'], 0.8)
            self.assertIn('Copter-4.7.2', pmdocs.version_of(f.name))
        finally:
            os.unlink(f.name)

    def test_psd_peak(self):
        import numpy as np
        fs = 10.0
        t = np.arange(0, 30, 1 / fs)
        sig = np.sin(2 * np.pi * 2.0 * t)
        f, p = analyze.psd(sig, fs, 5)
        self.assertAlmostEqual(float(f[int(np.argmax(p))]), 2.0, delta=0.2)


@unittest.skipUnless(SAMPLE and os.path.exists(SAMPLE), '未设置 SMARTTUNE_LOG')
class TestOnLog(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.log = analyze.Log(SAMPLE)
        cls.data = analyze.collect(cls.log)

    def test_records(self):
        self.assertGreater(len(self.log.raw), 1000)
        self.assertGreater(len(self.log.parm), 100)

    def test_summary_keys(self):
        s = self.data['summary']
        for k in ('meta', 'checks', 'findings', 'vibration', 'rate', 'params', 'events', 'verdict'):
            self.assertIn(k, s)

    def test_coverage(self):
        cov = self.data['summary']['coverage']
        self.assertGreater(cov['pct'], 99.0)

    def test_param_file(self):
        text = analyze.param_file_lines(self.log, self.data['summary']['suggestions'])
        self.assertTrue(text.endswith('\n'))
        lines = [l for l in text.splitlines() if l and not l.startswith('#')]
        for l in lines:
            self.assertIn(',', l)          # 必须都是 NAME,VALUE 形式

    def test_ekf_and_imu(self):
        s = self.data['summary']
        self.assertIn('ekf', s)
        self.assertTrue(s['imu_consistency'] is None or isinstance(s['imu_consistency'], list))

    def test_conservative_d_step(self):
        sug = {g['param']: g for g in self.data['summary']['suggestions']}
        g = sug.get('ATC_RAT_RLL_D')
        if g and not isinstance(g['suggested'], str):
            self.assertGreaterEqual(g['suggested'], 0.7 * g['current'] - 0.0002)  # 单次最多降 30%（四舍五入容差）

    def test_repeat_guard(self):
        s = self.data['summary']
        cur = s['params'].get('ATC_RAT_RLL_D')
        if cur is None or not s.get('vibration'):
            self.skipTest('无 D 参数')
        if not any(g['param'] == 'ATC_RAT_RLL_D' for g in s.get('suggestions', [])):
            self.skipTest('这份日志没有 D 的建议')
        prev = {'metrics': {'vibe_p95': s['vibration']['p95'][2] * 0.9},
                'suggestions': [{'param': 'ATC_RAT_RLL_D', 'suggested': cur}]}
        log = analyze.Log(SAMPLE)
        th = dict(analyze.config.THRESH)
        out = analyze.build_suggestions(log, th, analyze.vibration(log), analyze.motor_output(log),
                                        analyze.attitude_extremes(log), analyze.rate_metrics(log), prev=prev)
        d = [g for g in out if g['param'] == 'ATC_RAT_RLL_D']
        self.assertTrue(d and d[0]['suggested'] == '暂不改')

    def test_history_compare(self):
        from smarttune import history
        a = {'ts': 'A', 'file': 'a.bin', 'params': {'ATC_RAT_RLL_D': 0.02},
             'metrics': {'vibe_p95': 60.0, 'rate_roll_rms': 7.0},
             'param_hash': history.param_hash({'ATC_RAT_RLL_D': 0.02})}
        b = {'ts': 'B', 'file': 'b.bin', 'params': {'ATC_RAT_RLL_D': 0.014},
             'metrics': {'vibe_p95': 45.0, 'rate_roll_rms': 7.0},
             'param_hash': history.param_hash({'ATC_RAT_RLL_D': 0.014})}
        c = history.compare(a, b)
        self.assertEqual(len(c['param_changes']), 1)
        self.assertEqual(c['verdict'], '有改善')

    def test_compare_same_params(self):
        from smarttune import history
        p = dict(ts='A', file='a', params={'ATC_RAT_RLL_D': 0.02}, metrics={'vibe_p95': 50.0},
                 suggestions=[], param_hash=history.param_hash({'ATC_RAT_RLL_D': 0.02}))
        q = dict(ts='B', file='b', params={'ATC_RAT_RLL_D': 0.02}, metrics={'vibe_p95': 52.0},
                 suggestions=[], param_hash=history.param_hash({'ATC_RAT_RLL_D': 0.02}))
        r = history.compare(p, q)
        self.assertTrue(r['same_params'])
        self.assertEqual(r['verdict'], '自然波动')

    def test_compare_jump_warning(self):
        from smarttune import history
        p = dict(ts='A', file='a', params={'ATC_RAT_RLL_D': 0.02}, metrics={'vibe_p95': 50.0},
                 suggestions=[{'param': 'ATC_RAT_RLL_D', 'suggested': 0.004}],
                 param_hash=history.param_hash({'ATC_RAT_RLL_D': 0.02}))
        q = dict(ts='B', file='b', params={'ATC_RAT_RLL_D': 0.004}, metrics={'vibe_p95': 60.0},
                 suggestions=[], param_hash=history.param_hash({'ATC_RAT_RLL_D': 0.004}))
        r = history.compare(p, q)
        self.assertTrue(r['param_changes'][0]['jump'])
        self.assertTrue(r['warnings'])

    def test_airframe_naming(self):
        from smarttune import history
        data = {'airframes': {}}
        info = history.airframe_info(data, 'fp1', self.log)
        self.assertTrue(info['name'])
        history.rename(data, 'fp1', '二号机', self.log)
        rows = history.list_airframes(data)
        self.assertEqual(rows[0]['name'], '二号机')

    def test_parser_against_pymavlink(self):
        from smarttune import verify
        if not verify.available():
            self.skipTest('没装 pymavlink')
        r = verify.verify(SAMPLE, sample=5)
        self.assertTrue(r['ok'], f'不一致: {r["mismatches"][:3]}')
        self.assertEqual(r['mine'], r['theirs'])

    def test_report_html(self):
        html = report.render(self.data)
        self.assertIn('<!doctype html>', html)
        self.assertIn('<svg', html)
        self.assertIn(self.data['summary']['meta']['file'], html)

    def test_cli_analyze(self):
        with tempfile.TemporaryDirectory() as d:
            out = os.path.join(d, 'r.html')
            rc = main(['analyze', SAMPLE, '-o', out, '--json', os.path.join(d, 's.json'), '--no-color'])
            self.assertIn(rc, (0, 2))
            self.assertTrue(os.path.getsize(out) > 10000)
            with open(os.path.join(d, 's.json'), encoding='utf-8') as f:
                self.assertIn('meta', json.load(f))


if __name__ == '__main__':
    unittest.main()
