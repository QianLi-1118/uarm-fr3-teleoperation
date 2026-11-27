import argparse
import json
from pathlib import Path
import tempfile
import unittest

import yaml
import uarm_diagnose as d


class FakePort:
    def __init__(self, wrong_id=False):
        self.sent = []
        self.wrong_id = wrong_id

    def reset_input_buffer(self):
        pass

    def write(self, data):
        self.sent.append(data)

    def read_until(self, *args):
        requested = int(self.sent[-1][1:4])
        reply_id = (requested + 1) % 8 if self.wrong_id else requested
        return f'#{reply_id:03d}P{1500+requested:04d}!'.encode()


class DiagnoseTests(unittest.TestCase):
    def test_only_position_queries_and_order(self):
        port = FakePort()
        frame = d.read_frame(port, list(range(8)))
        self.assertEqual(frame['raw'], list(range(1500, 1508)))
        self.assertEqual(port.sent, [f'#{i:03d}PRAD!'.encode() for i in range(8)])
        self.assertEqual(len(frame['offset_ms']), 8)

    def test_wrong_id_fails_closed(self):
        with self.assertRaises(RuntimeError):
            d.read_frame(FakePort(wrong_id=True), list(range(8)))

    def test_stats_and_config(self):
        cfg, ids = d.load_config(d.DEFAULT_CONFIG)
        self.assertEqual(ids, list(range(8)))
        frames = [{'raw': [1500 + j] * 8} for j in (0, 2, -1, 1, 0)]
        stats = d.statistics_for_frames(frames)
        self.assertEqual(stats['median'], [1500] * 8)
        self.assertEqual(stats['peak_to_peak'], [3] * 8)
        self.assertTrue(all(a['calibration_status'] in ('unconfirmed', 'provisional', 'confirmed', 'operator_selected_default') for a in cfg['axes']))

    def test_config_cannot_confirm_unresolved_or_bad_return(self):
        with tempfile.TemporaryDirectory() as tmp:
            temp = Path(tmp)
            cfg, ids = d.load_config(d.DEFAULT_CONFIG)
            config_path = temp / 'config.yaml'
            config_path.write_text(yaml.safe_dump(cfg), encoding='utf-8')
            paths = []
            for name, value in [('a', 1500), ('b', 2000), ('back', 1550)]:
                path = temp / f'{name}.json'
                path.write_text(json.dumps({'ids': ids, 'frames': [{'raw': [value] + [1500]*7} for _ in range(3)]}))
                paths.append(str(path))
            args = argparse.Namespace(axis=1, a=paths[0], b=paths[1], return_a=paths[2], degrees=90,
                                      quality='measured', channel_review='clear', positive_direction='test',
                                      config=str(config_path))
            with self.assertRaisesRegex(ValueError, '回到 A'):
                d.save_axis(args, cfg, ids)
            args.quality = 'approximate'
            args.channel_review = 'unresolved'
            d.save_axis(args, cfg, ids)
            saved, _ = d.load_config(config_path)
            self.assertEqual(saved['axes'][0]['calibration_status'], 'provisional')
            self.assertAlmostEqual(saved['axes'][0]['rad_per_unit'], __import__('math').pi / 1000)
            self.assertEqual(saved['axes'][1]['calibration_status'], cfg['axes'][1]['calibration_status'])

    def test_reference_does_not_claim_calibration(self):
        with tempfile.TemporaryDirectory() as tmp:
            temp = Path(tmp)
            cfg, ids = d.load_config(d.DEFAULT_CONFIG)
            config_path = temp / 'config.yaml'
            config_path.write_text(yaml.safe_dump(cfg), encoding='utf-8')
            snapshot = temp / 'snapshot.json'
            snapshot.write_text(json.dumps({'ids': ids, 'captured_at': 'test',
                                            'frames': [{'raw': [1500 + j] * 8} for j in (0, 1, -1)]}))
            before = [(a['calibration_status'], a['zero_raw'], a['rad_per_unit']) for a in cfg['axes']]
            d.save_reference(argparse.Namespace(snapshot=str(snapshot), config=str(config_path)), cfg, ids)
            saved, _ = d.load_config(config_path)
            self.assertEqual(before, [(a['calibration_status'], a['zero_raw'], a['rad_per_unit']) for a in saved['axes']])
            self.assertEqual(saved['axes'][4]['reference_observation']['peak_to_peak_raw'], 2)


if __name__ == '__main__':
    unittest.main()
