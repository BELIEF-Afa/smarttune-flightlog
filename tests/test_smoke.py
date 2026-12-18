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
SAMPLE_ULG = os.environ.get('SMARTTUNE_ULG', '')


class TestPx4Unit(unittest.TestCase):
    def test_euler_roundtrip(self):
        from smarttune import px4log
        # 绕 z 转 90° 的四元数 (w,x,y,z) = (cos45, 0, 0, sin45)
        r, p, y = px4log._q2euler(np.array([2 ** -0.5]), np.array([0.0]),
                                  np.array([0.0]), np.array([2 ** -0.5]))
        self.assertAlmostEqual(float(r[0]), 0.0, places=6)
        self.assertAlmostEqual(float(p[0]), 0.0, places=6)
        self.assertAlmostEqual(float(y[0]), 90.0, places=4)

    def test_version_decode(self):
        from smarttune import px4log
        self.assertEqual(px4log._decode_version((1 << 24) | (18 << 16) | 0xFF), 'v1.18.0')
        self.assertEqual(px4log._decode_version(0), '')

    def test_gain_design_feasible(self):
        from smarttune import px4gain
        # 典型 5 寸机辨识结果量级：K=300 rad/s²/unit、τ=32 ms
        des = px4gain._design(300.0, 0.032, 1.0, 1.0 / (2 * 3.14159 * 20.0), 0.19, 0.0046)
        self.assertGreaterEqual(des['pm'], px4gain.PM_MIN - 1.0)
        self.assertLessEqual(des['smax'], px4gain.SMAX_MAX + 0.05)
        self.assertLessEqual(des['over'], px4gain.OS_MAX + 0.2)
        self.assertTrue(0.05 < des['P'] < 0.6)

    def test_step_metrics_lag(self):
        from smarttune import px4gain
        # 无阻尼（D=0、I 很小）时一阶系统阶跃应无过冲、t90 在 0.1–0.4 s
        st = px4gain._step_metrics(300.0, 0.032, 0.1, 0.001, 0.0, 0.008)
        self.assertGreater(st['t90'], 0.05)
        self.assertLess(st['t90'], 0.5)

    def test_identify_recovers_plant(self):
        from smarttune import px4gain
        import numpy as _np
        # 用已知模型闭环生成一段「日志」，再拟合回来
        K_true, tau_true, P, Ig, D = 300.0, 0.032, 0.19, 0.19, 0.0046
        n = int(4.0 / px4gain.DT_SIM)
        sp = 0.6 * _np.sin(2 * _np.pi * 0.35 * _np.arange(n) * px4gain.DT_SIM)
        w = px4gain._sim_closed_loop(sp, _np.zeros(n), None, P, Ig, D, K_true, tau_true, 0.0)
        K, tau, rms, r2 = px4gain._fit_kt(sp, w, P, Ig, D, 0.0, 200.0, 0.02)
        self.assertGreater(r2, 0.99)
        self.assertLess(abs(K - K_true) / K_true, 0.15)
        self.assertLess(abs(tau - tau_true) / tau_true, 0.25)


class TestPx4Log(unittest.TestCase):
    @unittest.skipUnless(SAMPLE_ULG and os.path.exists(SAMPLE_ULG), '没有 PX4 样例日志（SMARTTUNE_ULG）')
    def test_ulg_summary(self):
        from smarttune import analyze
        log = analyze.open_log(SAMPLE_ULG)
        self.assertTrue(getattr(log, 'is_px4', False))
        s = analyze.collect(log, trim_end=5.0)['summary']
        self.assertEqual(s['flavor'], 'px4')
        self.assertTrue(s['meta']['firmware'].startswith('PX4'))
        self.assertTrue(s['rate']['fs'] > 20)          # PX4 速率 50 Hz，不是 AP 的 10 Hz
        self.assertIsNotNone(s['vibration'])
        self.assertIsNotNone(s['motor'])
        html = report.render({'summary': s, 'charts': analyze.collect(log)['charts'],
                              'thresholds': analyze.config.THRESH})
        self.assertIn('参数体检总览', html)
        self.assertIn('参数体检 · 速率环', html)
        # 新模块 paramcheck：逐参数判定
        from smarttune import paramcheck
        rows = paramcheck.build_rows(s)
        by = {r['name']: r for r in rows}
        self.assertEqual(by['MPC_JERK_MAX']['status'], 'adjust')
        self.assertIn('MC_ROLLRATE_P', by)
        self.assertIn('unjudged', {r['status'] for r in rows})
        # log_29 是 JERK=60 那趟：应给出 MPC_JERK_MAX 60→30（回杆推力斜率 3.76 /s）
        jk = next(g for g in s['suggestions'] if g['param'] == 'MPC_JERK_MAX')
        self.assertEqual(jk['suggested'], 30)
        self.assertEqual((s.get('gain_analysis') or {}).get('jerk', {}).get('verdict'), 'lower')
        # 振动：PX4 用 Flight Review 的 4.905/9.81 两条线，三颗 IMU 取最差（log_29 最差 IMU2 p95 11.5 → 红区）
        self.assertAlmostEqual(s['provenance']['thresholds']['vibe_warn'], 4.905, places=3)
        self.assertAlmostEqual(s['provenance']['thresholds']['vibe_fail'], 9.81, places=2)
        vib = s['vibration']
        self.assertEqual(vib['inst'], 2)
        self.assertGreater(vib['by_imu']['2']['p95'], 9.81)
        gate = {c['name']: c for c in s['checks']}
        self.assertEqual(gate['加速度振动指标 p95（最差 IMU2）']['level'], 'fail')
        # 在机 FFT：sensor_gyro_fft 有峰频 → 陷波关着就判「建议调整」
        self.assertIsNotNone(vib.get('frequency'))
        self.assertGreater(vib['frequency']['hz'], 50)
        self.assertEqual(by['IMU_GYRO_DNF_EN']['status'], 'adjust')
        # 振动红区时不给 PID 增益建议
        self.assertFalse([g for g in s['suggestions'] if g['param'].startswith('MC_ROLLRATE')])
        # 采样规整度 + EKF 重置计数进了质量门
        names = {c['name'] for c in s['checks']}
        self.assertIn('采样间隔规整度', names)
        self.assertIn('resets', s['ekf'])          # EKF 姿态/位置重置计数（log_29 为 0 次，不进门）
        # 教学页（PX4 版）：面板顺序照 Flight Review、覆盖表、缺数据的面板不生成
        from smarttune import teach
        t = teach.render(s, log)
        self.assertIn('Flight Review', t)
        self.assertIn('4.0 覆盖表', t)
        self.assertIn('Altitude Estimate', t)
        self.assertIn('Vibration Metrics', t)
        self.assertIn('6. 调参流程', t)
        self.assertIn('7. 常见误判', t)
        c = teach.Ctx(log, s)
        pan = teach._build_panels(c)
        self.assertTrue(any(p['body'] for p in pan))
        self.assertTrue(all(p['body'] is None or p['miss'] is None for p in pan))
        miss = [p['en'] for p in pan if not p['body']]
        self.assertNotIn('Altitude Estimate', miss)
        # 证据放大面板（本趟要改的参数 → 按事件切段）
        self.assertIn('id="pzoom"', t)
        self.assertIn('证据放大', t)
        c2 = teach.Ctx(log, s)
        self.assertTrue(teach.p_jerk_zoom(c2) is not None)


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

    def test_step_pulse_rejected(self):
        """50 Hz 下一段 0.2 s 宽的指令脉冲（打杆冲一下就回）不是阶跃，不能量出 700% 超调。

        log_39 里 pitch 25.9 s 就是这么一段：PDes 从 -8 冲到 +105、0.3 s 又打回 -81，
        旧判据把 post 段的中位当成「阶跃后的稳态」，算出 711.7% 超调。
        """
        import numpy as np
        from smarttune import analyze as A
        fs = 50.0
        t = np.arange(0, 12, 1 / fs)
        des = np.zeros_like(t)
        des[(t >= 5.0) & (t < 5.35)] = 100.0          # 脉冲：0.35 s 就回收
        act = des * (1 - np.exp(-(t - 5.0).clip(0) / 0.1)) + 8.0 * (des > 0)
        rate = dict(t=t, fs=fs, rdes=np.zeros_like(t), r=np.zeros_like(t), pdes=des, p=act)
        out = A.step_response(None, rate)
        self.assertEqual(len(out['segments']), 0)
        # 真正的阶跃（保持 3 s）仍然要认出来，且上升时间按 50 Hz 分辨率能给出
        des2 = np.where(t >= 5.0, 40.0, 0.0)
        act2 = np.where(t >= 5.0, 40.0 * (1 - np.exp(-(t - 5.0) / 0.15)), 0.0)
        rate2 = dict(t=t, fs=fs, rdes=des2, r=act2, pdes=np.zeros_like(t), p=np.zeros_like(t))
        out2 = A.step_response(None, rate2)
        self.assertEqual(len(out2['segments']), 1)
        self.assertIsNotNone(out2['segments'][0]['rise'])
        self.assertLess(out2['segments'][0]['overshoot'], 5)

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
