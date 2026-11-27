#!/usr/bin/env python3
"""U-Arm position-query-only diagnostics. No robot or servo control commands."""
import argparse
from datetime import datetime
import json
import math
import os
from pathlib import Path
import re
import stat
import statistics
import sys
import tempfile
import time

import serial
import yaml

ROOT = Path(__file__).resolve().parent
DEFAULT_CONFIG = ROOT / 'uarm_config.yaml'


def load_config(path):
    with open(path, encoding='utf-8') as f:
        cfg = yaml.safe_load(f)
    axes = cfg['axes']
    if len(axes) != 7 or [a['axis'] for a in axes] != list(range(1, 8)):
        raise ValueError('配置必须包含按顺序排列的七个轴')
    ids = [a['servo_id'] for a in axes] + [cfg['gripper']['servo_id']]
    if len(set(ids)) != 8 or any(not isinstance(i, int) or i < 0 or i > 999 for i in ids):
        raise ValueError('必须配置八个不重复的有效舵机 ID')
    return cfg, ids


def read_frame(port, ids):
    """Send only PRAD position requests, preserving per-channel timing."""
    start = time.monotonic_ns()
    values, offsets_ms = [], []
    for servo_id in ids:
        port.reset_input_buffer()
        port.write(f'#{servo_id:03d}PRAD!'.encode('ascii'))
        reply = port.read_until(b'!', 128)
        match = re.fullmatch(rf'#{servo_id:03d}P(\d{{4}})!', reply.decode('ascii', errors='replace').strip())
        if not match:
            raise RuntimeError(f'ID {servo_id} 响应无效或超时: {reply!r}')
        values.append(int(match.group(1)))
        offsets_ms.append(round((time.monotonic_ns() - start) / 1e6, 3))
    return {'time_ns': start, 'raw': values, 'offset_ms': offsets_ms}


def statistics_for_frames(frames):
    if len(frames) < 3:
        raise ValueError('至少需要 3 帧样本')
    columns = list(zip(*(frame['raw'] for frame in frames)))
    if len(columns) != 8:
        raise ValueError('样本必须为八通道')
    med = [statistics.median(c) for c in columns]
    return {'count': len(frames), 'median': med,
            'peak_to_peak': [max(c) - min(c) for c in columns],
            'mad': [round(statistics.median(abs(x - med[i]) for x in c), 2)
                    for i, c in enumerate(columns)]}


def read_snapshot(path):
    with open(path, encoding='utf-8') as f:
        record = json.load(f)
    frames = record['frames']
    stats = statistics_for_frames(frames)
    return record, stats


def open_port(path, baud):
    return serial.Serial(path, baud, timeout=.15, write_timeout=.15, exclusive=True)


def snapshot(args, cfg, ids):
    frames = []
    with open_port(args.port, cfg['device']['baud']) as port:
        for _ in range(args.count):
            frames.append(read_frame(port, ids))
    stats = statistics_for_frames(frames)
    record = {'kind': 'uarm_snapshot', 'captured_at': datetime.now().astimezone().isoformat(),
              'port': args.port, 'resolved_port': str(Path(args.port).resolve()),
              'ids': ids, 'stats': stats, 'frames': frames}
    with open(args.output, 'x', encoding='utf-8') as f:
        json.dump(record, f, ensure_ascii=False, indent=2)
    print('中位数:', stats['median'])
    print('峰峰值:', stats['peak_to_peak'])
    print('中位绝对偏差:', stats['mad'])
    print('已保存:', args.output)


def display_line(elapsed, frame, baseline, cfg):
    chunks = []
    for i, value in enumerate(frame['raw']):
        delta = value - baseline[i]
        axis = cfg['axes'][i] if i < 7 else None
        has_scale = axis is not None and axis.get('rad_per_unit') is not None
        calibrated = has_scale and axis.get('calibration_status') == 'confirmed'
        scale = math.degrees(axis['rad_per_unit']) if has_scale else cfg['angle_display']['provisional_deg_per_unit']
        label = ('已标' if calibrated else '默认' if axis and axis.get('calibration_status') == 'operator_selected_default'
                 else '待核' if has_scale else '估')
        chunks.append(f"ID{frame['ids'][i]}:{value:4d} Δ{delta:+5.0f} {label}{delta*scale:+6.1f}°")
    return f'{elapsed:6.2f}s | ' + ' | '.join(chunks)


def watch(args, cfg, ids):
    if args.reference:
        ref_record, ref = read_snapshot(args.reference)
        if ref_record['ids'] != ids:
            raise ValueError('参考快照中的 ID 顺序与配置不一致')
        baseline = ref['median']
    else:
        baseline = None
    output = open(args.output, 'x', encoding='utf-8') if args.output else None
    frames = 0
    try:
        if output:
            output.write(json.dumps({'kind': 'metadata', 'port': args.port, 'ids': ids,
                                     'reference': args.reference, 'time': datetime.now().astimezone().isoformat()}, ensure_ascii=False) + '\n')
        with open_port(args.port, cfg['device']['baud']) as port:
            start = time.monotonic()
            next_print = 0.0
            print('只读 PRAD；角度相对参考位置，标“估”表示比例尚未标定。Ctrl+C 结束。', flush=True)
            while args.duration <= 0 or time.monotonic() - start < args.duration:
                frame = read_frame(port, ids)
                frame['ids'] = ids
                if baseline is None:
                    baseline = frame['raw'][:]
                elapsed = time.monotonic() - start
                frame['elapsed_s'] = round(elapsed, 6)
                if output:
                    output.write(json.dumps(frame, ensure_ascii=False) + '\n')
                    output.flush()
                frames += 1
                if elapsed >= next_print:
                    print(display_line(elapsed, frame, baseline, cfg), flush=True)
                    next_print = elapsed + args.interval
    except KeyboardInterrupt:
        print('\n已停止。')
    finally:
        if output:
            output.close()
        print(f'记录 {frames} 帧' + (f'，文件: {args.output}' if args.output else ''))


def analyze(args, cfg, ids):
    records = [read_snapshot(p) for p in (args.a, args.b, args.return_a)]
    for record, _ in records:
        if record['ids'] != ids:
            raise ValueError('快照中 ID 顺序与当前配置不一致')
    a, b, back = [r[1] for r in records]
    delta = [b['median'][i] - a['median'][i] for i in range(8)]
    returned = [back['median'][i] - a['median'][i] for i in range(8)]
    target = args.axis - 1
    print(f'第 {args.axis} 轴 / ID {ids[target]}:')
    print('ID      A中位数    B中位数    B-A    返回A-A    A噪声峰峰')
    for i in range(8):
        print(f'{ids[i]:2d}  {a["median"][i]:10.1f} {b["median"][i]:10.1f} {delta[i]:+7.1f} {returned[i]:+10.1f} {a["peak_to_peak"][i]:11.1f}')
    if delta[target] == 0:
        print('目标通道未变化，无法估算比例。')
    elif args.degrees is not None:
        if args.degrees <= 0:
            raise ValueError('角度幅度必须为正数')
        scale = args.degrees / abs(delta[target])
        print(f'按输入幅度 {args.degrees:g}° 估算: {scale:.6f} °/原始单位, {math.radians(scale):.8f} rad/原始单位')
        print('参考角度精度、运动方向和相邻通道变化需人工核对；本命令不会确认或写入配置。')
    print('其他通道变化不自动判为机械联动；请结合往返曲线、持稳方式及重复测试判断。')


def write_config_atomic(path, cfg):
    target = Path(path)
    before = target.stat()
    temp_name = None
    try:
        with tempfile.NamedTemporaryFile('w', encoding='utf-8', dir=target.parent,
                                         prefix='.uarm-config-', delete=False) as temp:
            temp_name = temp.name
            yaml.safe_dump(cfg, temp, allow_unicode=True, sort_keys=False)
            temp.flush()
            os.fchmod(temp.fileno(), stat.S_IMODE(before.st_mode))
            os.fsync(temp.fileno())
        after = target.stat()
        if (before.st_mtime_ns, before.st_size) != (after.st_mtime_ns, after.st_size):
            raise RuntimeError('配置文件在写入期间被修改，已放弃保存')
        os.replace(temp_name, target)
        temp_name = None
    finally:
        if temp_name:
            Path(temp_name).unlink(missing_ok=True)


def save_reference(args, cfg, ids):
    record, stats = read_snapshot(args.snapshot)
    if record['ids'] != ids:
        raise ValueError('快照 ID 顺序与配置不一致')
    for i, axis in enumerate(cfg['axes']):
        axis['reference_observation'] = {
            'raw_median': stats['median'][i],
            'peak_to_peak_raw': stats['peak_to_peak'][i],
            'mad_raw': stats['mad'][i],
            'count': stats['count'],
            'captured_at': record['captured_at'],
            'snapshot': str(Path(args.snapshot).resolve()),
            'note': '本次姿态参考，非机械零点；峰峰值含采样期间可能的运动和离群值',
        }
    write_config_atomic(args.config, cfg)
    print('已保存七轴本次参考和波动观测；未改变标定状态或零点。')


def save_axis(args, cfg, ids):
    records = [read_snapshot(p) for p in (args.a, args.b, args.return_a)]
    if any(record['ids'] != ids for record, _ in records):
        raise ValueError('快照 ID 顺序与配置不一致')
    a, b, back = [r[1] for r in records]
    index = args.axis - 1
    delta = b['median'][index] - a['median'][index]
    if not math.isfinite(args.degrees) or args.degrees == 0:
        raise ValueError('角度必须为非零有限值')
    if abs(delta) < max(20, 5 * a['peak_to_peak'][index]):
        raise ValueError('目标通道变化太小，无法与零点噪声区分')
    return_error = back['median'][index] - a['median'][index]
    if args.quality == 'measured' and abs(return_error) > max(20, 3 * a['peak_to_peak'][index]):
        raise ValueError('回到 A 的误差较大，不能保存为已确认标定')
    if args.quality == 'measured' and args.channel_review != 'clear':
        raise ValueError('其他通道尚未排除异常，不能保存为已确认标定')
    per_unit = math.radians(args.degrees) / delta
    axis = cfg['axes'][index]
    axis['rad_per_unit'] = per_unit
    axis['zero_raw'] = a['median'][index]
    axis['calibration_status'] = 'confirmed' if args.quality == 'measured' else 'provisional'
    axis['calibration'] = {
        'physical_positive_direction': args.positive_direction,
        'signed_angle_deg': args.degrees,
        'angle_quality': args.quality,
        'raw_delta': delta,
        'return_error_raw': return_error,
        'zero_peak_to_peak_raw': a['peak_to_peak'][index],
        'zero_mad_raw': a['mad'][index],
        'other_channels_review': args.channel_review,
        'snapshots': [str(Path(x).resolve()) for x in (args.a, args.b, args.return_a)],
        'updated_at': datetime.now().astimezone().isoformat(),
    }
    write_config_atomic(args.config, cfg)
    print(f'第 {args.axis} 轴已保存为 {axis["calibration_status"]}: {per_unit:.9f} rad/原始单位')
    print('舵机原始方向与 FR3 仿真映射方向分别记录；本命令不会控制 FR3。')


def trace(args, cfg, ids):
    ref_record, ref = read_snapshot(args.reference)
    end_record, end = read_snapshot(args.end_snapshot)
    if ref_record['ids'] != ids or end_record['ids'] != ids:
        raise ValueError('快照 ID 顺序与配置不一致')
    with open(args.input, encoding='utf-8') as f:
        rows = [json.loads(line) for line in f if line.strip()]
    frames = [r for r in rows if 'raw' in r]
    if not frames or any(r.get('ids') != ids or len(r['raw']) != 8 for r in frames):
        raise ValueError('连续记录为空或 ID 顺序不匹配')
    axis = args.axis - 1
    span = end['median'][axis] - ref['median'][axis]
    if abs(span) < 20:
        raise ValueError('两个端点的目标轴位移不足')
    mid = [r for r in frames if .1 <= (r['raw'][axis] - ref['median'][axis]) / span <= .9]
    print(f'共 {len(frames)} 帧，目标轴经过两端之间 10%～90% 的帧数: {len(mid)}')
    print('ID   相对A峰值   中间段中位变化   超阈连续帧数   阈值')
    for i in range(8):
        values = [r['raw'][i] - ref['median'][i] for r in frames]
        middle = [r['raw'][i] - ref['median'][i] for r in mid]
        threshold = max(10, 3 * ref['peak_to_peak'][i])
        longest = current = 0
        for value in values:
            current = current + 1 if abs(value) > threshold else 0
            longest = max(longest, current)
        midtext = f'{statistics.median(middle):+.1f}' if middle else '无'
        print(f'{ids[i]:2d} {max(abs(x) for x in values):10.1f} {midtext:>16} {longest:14d} {threshold:6.1f}')
    print('阈值仅用于筛查，不能证明故障或消除噪声；通道顺序轮询，帧内并非同时采样。')


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--config', default=str(DEFAULT_CONFIG))
    parser.add_argument('--port', help='覆盖配置中的串口')
    sub = parser.add_subparsers(dest='command', required=True)
    w = sub.add_parser('watch', help='实时显示八通道相对原始值与角度估计')
    w.add_argument('--reference', help='snapshot 的 JSON 文件')
    w.add_argument('--duration', type=float, default=0, help='记录秒数；0 为持续到 Ctrl+C')
    w.add_argument('--interval', type=float, default=.5, help='显示间隔秒数')
    w.add_argument('--output', help='将逐帧数据记录到新的 JSONL 文件')
    s = sub.add_parser('snapshot', help='采集固定姿态的多帧数据')
    s.add_argument('--count', type=int, default=30)
    s.add_argument('--output', required=True)
    a = sub.add_parser('analyze', help='比较 A、B、返回 A 的八通道变化')
    a.add_argument('--axis', type=int, required=True, choices=range(1, 8))
    a.add_argument('--a', required=True)
    a.add_argument('--b', required=True)
    a.add_argument('--return-a', required=True)
    a.add_argument('--degrees', type=float, help='操作者提供的 A 到 B 角度幅度（度）')
    v = sub.add_parser('save-axis', help='保存单轴标定；近似角度只保存为 provisional')
    v.add_argument('--axis', type=int, required=True, choices=range(1, 8))
    v.add_argument('--a', required=True)
    v.add_argument('--b', required=True)
    v.add_argument('--return-a', required=True)
    v.add_argument('--degrees', type=float, required=True, help='A 到 B 的有符号角度，单位度')
    v.add_argument('--positive-direction', required=True, help='所选物理正方向的文字说明')
    v.add_argument('--quality', required=True, choices=['approximate', 'measured'])
    v.add_argument('--channel-review', required=True, choices=['clear', 'unresolved'])
    r = sub.add_parser('save-reference', help='保存七轴当前姿态参考及波动观测，不改变标定状态')
    r.add_argument('--snapshot', required=True)
    t = sub.add_parser('trace', help='查看连续记录中各通道变化和持续帧数')
    t.add_argument('--axis', type=int, required=True, choices=range(1, 8))
    t.add_argument('--input', required=True)
    t.add_argument('--reference', required=True)
    t.add_argument('--end-snapshot', required=True)
    args = parser.parse_args()
    if args.command == 'snapshot' and not 3 <= args.count <= 300:
        parser.error('count 必须在 3～300 之间')
    if args.command == 'watch' and (args.duration < 0 or args.interval <= 0):
        parser.error('duration 不能为负，interval 必须为正')
    cfg, ids = load_config(args.config)
    args.port = args.port or cfg['device']['port']
    try:
        {'snapshot': snapshot, 'watch': watch, 'analyze': analyze, 'save-axis': save_axis,
         'save-reference': save_reference, 'trace': trace}[args.command](args, cfg, ids)
    except (OSError, ValueError, RuntimeError, KeyError, serial.SerialException) as exc:
        print(f'诊断终止: {exc}', file=sys.stderr)
        return 1
    return 0


if __name__ == '__main__':
    sys.exit(main())
