# -*- coding: utf-8 -*-
"""TFmini 诊断记录（tfmini_diag.jsonl）与 /diagnostics 订阅的离线检查。"""

import json
import math
import sys
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT))
sys.path.insert(0, str(ROOT / 'sim' / 'stubs'))

from vb09.common.geom import quat_from_euler
from vb09.flight import tfmini_diag
from vb09.flight.ground_clearance_input import start_ground_clearance


def pitch(degrees):
    return quat_from_euler(0.0, math.radians(degrees), 0.0)


def read_jsonl(path):
    rows = []
    with open(path, encoding='utf-8') as f:
        for line in f:
            line = line.strip()
            if line:
                rows.append(json.loads(line))
    return rows


class TfminiDiagWriterTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = str(Path(self.tmp.name) / 'tfmini_diag.jsonl')
        self.assertTrue(tfmini_diag.init(self.path))

    def tearDown(self):
        tfmini_diag.close()
        self.tmp.cleanup()

    @staticmethod
    def obs(valid, reason, clearance=1.6):
        return SimpleNamespace(valid=valid, reason=reason, age_s=0.02, stamp_s=10.0,
                               slant_m=clearance, clearance_m=clearance if valid else None)

    def test_diag_rows_obs_transitions_and_summary(self):
        tfmini_diag.diag({'t': 10.1, 'stamp': 10.0, 'status': 'ok', 'raw_distance_cm': 160,
                          'strength': 220, 'age_s': 0.02, 'frames': 5000, 'valid_frames': 4000,
                          'checksum_errors': 1, 'discarded_backlogs': 2, 'mode': 'observe'})
        tfmini_diag.diag({'t': 11.1, 'stamp': 11.0, 'status': 'weak_signal', 'raw_distance_cm': 160,
                          'strength': 40, 'age_s': 0.02, 'frames': 5100, 'valid_frames': 4000,
                          'checksum_errors': 1, 'discarded_backlogs': 2, 'mode': 'observe'})
        # 有效 → 无效（0.23 s 短异常，落在两次 1 Hz 诊断之间）→ 无效期内 reason 变化 → 恢复
        tfmini_diag.observe(12.00, self.obs(True, 'ok'))
        tfmini_diag.observe(12.10, self.obs(False, 'stale_range'))
        tfmini_diag.observe(12.20, self.obs(False, 'stale_range'))
        tfmini_diag.observe(12.30, self.obs(False, 'stale_attitude'))
        tfmini_diag.observe(12.33, self.obs(True, 'ok'))
        tfmini_diag.close()

        rows = read_jsonl(self.path)
        kinds = [r['kind'] for r in rows]
        self.assertEqual(kinds, ['header', 'diag', 'diag', 'obs_begin', 'obs_reason', 'obs_end', 'summary'])

        first = rows[1]
        self.assertEqual(first['status'], 'ok')
        self.assertEqual(first['raw_distance_cm'], 160)
        self.assertEqual(first['strength'], 220)
        self.assertEqual((first['frames'], first['valid_frames']), (5000, 4000))
        self.assertEqual((first['checksum_errors'], first['discarded_backlogs']), (1, 2))
        self.assertAlmostEqual(first['age_s'], 0.02)

        begin = rows[3]
        self.assertEqual(begin['reason'], 'stale_range')
        self.assertAlmostEqual(begin['t'], 12.10)
        end = rows[5]
        self.assertEqual(end['reason'], 'ok')
        self.assertAlmostEqual(end['duration_s'], 0.33, places=3)

        summary = rows[6]
        self.assertEqual(summary['diag_records'], 2)
        self.assertEqual(summary['status_counts'], {'ok': 1, 'weak_signal': 1})
        self.assertEqual(summary['obs_reason_counts'],
                         {'ok': 2, 'stale_range': 2, 'stale_attitude': 1})
        self.assertEqual(summary['invalid_episodes'], 1)
        self.assertAlmostEqual(summary['longest_invalid_s'], 0.33, places=3)
        self.assertFalse(summary['open_invalid'])

    def test_first_observation_invalid_counts_as_episode(self):
        tfmini_diag.observe(1.00, self.obs(False, 'no_range'))
        tfmini_diag.observe(1.50, self.obs(True, 'ok'))
        tfmini_diag.close()
        rows = read_jsonl(self.path)
        self.assertEqual([r['kind'] for r in rows], ['header', 'obs_begin', 'obs_end', 'summary'])
        self.assertAlmostEqual(rows[2]['duration_s'], 0.50, places=3)
        self.assertEqual(rows[3]['invalid_episodes'], 1)

    def test_failed_open_and_writes_never_raise(self):
        missing = str(Path(self.tmp.name) / 'no_such_dir' / 'tfmini_diag.jsonl')
        self.assertFalse(tfmini_diag.init(missing))
        self.assertTrue(tfmini_diag.error())
        # 未打开时所有记录函数都必须安静地吞掉异常
        tfmini_diag.diag({'t': 1.0, 'status': 'ok'})
        tfmini_diag.observe(1.0, self.obs(False, 'stale_range'))
        tfmini_diag.observe(1.1, self.obs(True, 'ok'))
        tfmini_diag.summary()
        tfmini_diag.fsync()
        tfmini_diag.close()
        # 关闭后再次调用也不能抛异常
        tfmini_diag.diag({'t': 2.0, 'status': 'ok'})
        tfmini_diag.close()


class GroundClearanceDiagnosticsTest(unittest.TestCase):
    def setUp(self):
        self.tmp = tempfile.TemporaryDirectory()
        self.path = str(Path(self.tmp.name) / 'tfmini_diag.jsonl')
        self.assertTrue(tfmini_diag.init(self.path))
        self.now = 10.0
        self.ros = SimpleNamespace(
            get_param=Mock(return_value={
                'enabled': True,
                'range_topic': '/test/range',
                'attitude_topic': '/test/attitude',
                'range_frame_id': 'down',
                'sensor_offset_flu_m': [0, 0, -0.2],
                'sensor_to_body_quat_xyzw': list(pitch(90)),
            }),
            Subscriber=Mock(return_value=SimpleNamespace(unregister=lambda: None)),
            loginfo=Mock(),
            Time=SimpleNamespace(now=lambda: SimpleNamespace(to_sec=lambda: self.now)),
        )

    def tearDown(self):
        tfmini_diag.close()
        self.tmp.cleanup()

    def stamp(self, seconds):
        return SimpleNamespace(to_sec=lambda: seconds)

    def test_diagnostics_subscription_and_obs_transitions_are_logged(self):
        with patch.multiple('sensor_msgs.msg', Imu=object, Range=object, create=True):
            reader = start_ground_clearance(self.ros)
        callbacks = {call.args[0]: call.args[2] for call in self.ros.Subscriber.call_args_list}
        self.assertIn('/diagnostics', callbacks)

        values = [
            SimpleNamespace(key='mode', value='observe'),
            SimpleNamespace(key='raw_distance_cm', value='160'),
            SimpleNamespace(key='strength', value='40'),
            SimpleNamespace(key='age_s', value='0.02'),
            SimpleNamespace(key='frames', value='5000'),
            SimpleNamespace(key='valid_frames', value='4000'),
            SimpleNamespace(key='checksum_errors', value='0'),
            SimpleNamespace(key='discarded_backlogs', value='1'),
        ]
        message = SimpleNamespace(
            header=SimpleNamespace(stamp=self.stamp(10.0)),
            status=[
                SimpleNamespace(name='/other_node', message='ok', values=[]),
                SimpleNamespace(name='/tfmini_plus', message='weak_signal', values=values),
            ],
        )
        callbacks['/diagnostics'](message)

        imu = SimpleNamespace(header=SimpleNamespace(stamp=self.stamp(10.0)),
                              orientation=SimpleNamespace(x=0, y=0, z=0, w=1),
                              orientation_covariance=[0])
        reading = SimpleNamespace(header=SimpleNamespace(stamp=self.stamp(10.0), frame_id='down'),
                                  range=2.0, min_range=0.1, max_range=12.0)
        callbacks['/test/attitude'](imu)
        callbacks['/test/range'](reading)

        self.assertTrue(reader().valid)               # 有效
        self.now = 10.30                              # 0.30 s 无新样本 → stale_range（落在 1 Hz 采样之间）
        obs = reader()
        self.assertFalse(obs.valid)
        self.assertEqual(obs.reason, 'stale_range')
        self.now = 10.33
        callbacks['/test/range'](SimpleNamespace(
            header=SimpleNamespace(stamp=self.stamp(10.33), frame_id='down'),
            range=2.0, min_range=0.1, max_range=12.0))
        callbacks['/test/attitude'](SimpleNamespace(
            header=SimpleNamespace(stamp=self.stamp(10.33)),
            orientation=SimpleNamespace(x=0, y=0, z=0, w=1), orientation_covariance=[0]))
        self.assertTrue(reader().valid)               # 恢复

        tfmini_diag.close()
        rows = read_jsonl(self.path)
        kinds = [r['kind'] for r in rows]
        self.assertIn('diag', kinds)
        diag = [r for r in rows if r['kind'] == 'diag'][0]
        self.assertEqual(diag['status'], 'weak_signal')
        self.assertEqual(diag['raw_distance_cm'], 160)
        self.assertEqual(diag['strength'], 40)
        self.assertEqual(diag['frames'], 5000)
        self.assertEqual(diag['valid_frames'], 4000)
        self.assertEqual(diag['discarded_backlogs'], 1)
        self.assertEqual(diag['mode'], 'observe')
        self.assertAlmostEqual(diag['stamp'], 10.0)

        begin = [r for r in rows if r['kind'] == 'obs_begin']
        end = [r for r in rows if r['kind'] == 'obs_end']
        self.assertEqual(len(begin), 1)
        self.assertEqual(begin[0]['reason'], 'stale_range')
        self.assertEqual(len(end), 1)
        self.assertAlmostEqual(end[0]['duration_s'], 0.33, places=2)
        summary = [r for r in rows if r['kind'] == 'summary'][0]
        self.assertEqual(summary['invalid_episodes'], 1)
        self.assertGreaterEqual(summary['obs_reason_counts'].get('ok', 0), 2)

    def test_bad_diagnostics_message_does_not_break_reading(self):
        with patch.multiple('sensor_msgs.msg', Imu=object, Range=object, create=True):
            start_ground_clearance(self.ros)
        callbacks = {call.args[0]: call.args[2] for call in self.ros.Subscriber.call_args_list}
        # 缺 header / values 结构异常都不能抛异常，也不能影响后续测距读取
        callbacks['/diagnostics'](SimpleNamespace(status=[SimpleNamespace(name='/tfmini_plus')]))
        callbacks['/diagnostics'](SimpleNamespace(header=SimpleNamespace(stamp=self.stamp(10.0)),
                                                  status=[SimpleNamespace(name='/tfmini_plus',
                                                                          message='ok',
                                                                          values=[SimpleNamespace(key='strength', value='abc')])]))
        tfmini_diag.close()
        rows = read_jsonl(self.path)
        diag = [r for r in rows if r['kind'] == 'diag'][-1]
        self.assertEqual(diag['status'], 'ok')
        self.assertIsNone(diag['strength'])
        self.assertIsNone(diag['raw_distance_cm'])


if __name__ == '__main__':
    unittest.main()
