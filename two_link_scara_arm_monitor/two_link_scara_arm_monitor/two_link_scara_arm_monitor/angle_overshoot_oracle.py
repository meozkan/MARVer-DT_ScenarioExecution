import argparse
import asyncio
import csv
import json
import math
import os
import signal
import time

import websockets
from websockets.exceptions import ConnectionClosed

DEFAULT_TOPIC = (
    'world/TwoLinkSCARARobotArm_world/model/TwoLinkSCARARobotArm_model/joint_state'
)


def _is_number(value):
    return isinstance(value, (int, float)) and not isinstance(value, bool)


def extract_stamp(event, payload):
    event_time = event.get('time')
    if _is_number(event_time) and math.isfinite(event_time) and event_time > 0.0:
        return float(event_time)

    header = payload.get('header')
    if isinstance(header, dict):
        stamp = header.get('stamp')
        if isinstance(stamp, dict):
            sec = stamp.get('sec', stamp.get('secs', 0))
            nsec = stamp.get('nanosec', stamp.get('nsecs', 0))
            if _is_number(sec) and _is_number(nsec):
                val = float(sec) + float(nsec) * 1e-9
                if math.isfinite(val) and val > 0.0:
                    return val

    return time.time()


def extract_joint_angles(event, target_topic, j1_name, j2_name):
    if not isinstance(event, dict):
        return None, None, None

    topic = str(event.get('topic', '')).lstrip('/')
    if topic != target_topic:
        return None, None, None

    payload = event.get('msg') if isinstance(event.get('msg'), dict) else event
    if not isinstance(payload, dict):
        return None, None, None

    names = payload.get('name')
    positions = payload.get('position')

    if isinstance(positions, str) and positions.startswith('array(') and '[' in positions:
        inner = positions[positions.find('['):positions.rfind(']') + 1]
        try:
            positions = json.loads(inner)
        except json.JSONDecodeError:
            return None, None, None

    if not isinstance(names, list) or not isinstance(positions, list):
        return None, None, None

    try:
        idx1 = names.index(j1_name)
        idx2 = names.index(j2_name)
    except ValueError:
        return None, None, names

    if max(idx1, idx2) >= len(positions):
        return None, None, names

    try:
        t1 = float(positions[idx1])
        t2 = float(positions[idx2])
    except (TypeError, ValueError):
        return None, None, names

    if not (math.isfinite(t1) and math.isfinite(t2)):
        return None, None, names

    stamp = extract_stamp(event, payload)
    return stamp, (t1, t2), None


async def run_oracle(args):
    target1_rad = math.radians(args.target1_deg)
    target2_rad = math.radians(args.target2_deg)
    tol_rad = math.radians(args.tol_deg)
    target_topic = args.topic.lstrip('/')

    os.makedirs(os.path.dirname(os.path.abspath(args.csv_out)), exist_ok=True)
    os.makedirs(os.path.dirname(os.path.abspath(args.jsonl_out)), exist_ok=True)

    stats = {
        'total': 0,
        'violations': 0,
        'last_print': 0.0,
        'last_warn': 0.0,
        'first_seen': False,
    }

    stop_event = asyncio.Event()
    loop = asyncio.get_running_loop()
    for sig in (signal.SIGINT, signal.SIGTERM):
        try:
            loop.add_signal_handler(sig, stop_event.set)
        except (NotImplementedError, RuntimeError):
            pass

    csv_file = None
    jsonl_file = None
    try:
        csv_file = open(args.csv_out, 'w', newline='', encoding='utf-8')
        csv_writer = csv.writer(csv_file)
        csv_writer.writerow([
            'time',
            'teta1_rad', 'teta1_deg', 'target1_deg', 'overshoot1_deg',
            'teta2_rad', 'teta2_deg', 'target2_deg', 'overshoot2_deg',
            'violated_joints',
        ])
        jsonl_file = open(args.jsonl_out, 'w', encoding='utf-8')

        async def handler(websocket, path=None):
            try:
                async for raw_message in websocket:
                    try:
                        event = json.loads(raw_message)
                    except json.JSONDecodeError:
                        await websocket.send(json.dumps({'verdict': 'currently_true'}))
                        continue

                    verdict = 'currently_true'
                    stamp, angles, missing_names = extract_joint_angles(
                        event, target_topic, args.joint1_name, args.joint2_name
                    )

                    if missing_names is not None:
                        now = time.monotonic()
                        if now - stats['last_warn'] >= 5.0:
                            print(
                                f'[UYARI] Beklenen eklemler bulunamadı '
                                f'({args.joint1_name}, {args.joint2_name}). '
                                f'Gelen eklemler: {missing_names}'
                            )
                            stats['last_warn'] = now

                    if angles is not None:
                        stats['total'] += 1
                        if not stats['first_seen']:
                            stats['first_seen'] = True
                            print(
                                f'[BİLGİ] İlk joint_state mesajı alındı '
                                f'(t={stamp:.3f}s, topic=/{target_topic})'
                            )

                        t1, t2 = angles
                        over1 = t1 > (target1_rad + tol_rad)
                        over2 = t2 > (target2_rad + tol_rad)

                        if over1 or over2:
                            verdict = 'currently_false'
                            stats['violations'] += 1

                            violated = []
                            if over1:
                                violated.append(args.joint1_name)
                            if over2:
                                violated.append(args.joint2_name)
                            violated_str = ','.join(violated)

                            t1_deg = math.degrees(t1)
                            t2_deg = math.degrees(t2)
                            os1_deg = t1_deg - args.target1_deg
                            os2_deg = t2_deg - args.target2_deg

                            csv_writer.writerow([
                                f'{stamp:.6f}',
                                f'{t1:.6f}', f'{t1_deg:.4f}', f'{args.target1_deg:.2f}', f'{os1_deg:.4f}',
                                f'{t2:.6f}', f'{t2_deg:.4f}', f'{args.target2_deg:.2f}', f'{os2_deg:.4f}',
                                violated_str,
                            ])
                            csv_file.flush()

                            record = {
                                'time': stamp,
                                'verdict': verdict,
                                'violated_joints': violated,
                                'teta1_rad': t1,
                                'teta1_deg': t1_deg,
                                'target1_deg': args.target1_deg,
                                'overshoot1_deg': os1_deg,
                                'teta2_rad': t2,
                                'teta2_deg': t2_deg,
                                'target2_deg': args.target2_deg,
                                'overshoot2_deg': os2_deg,
                            }
                            jsonl_file.write(json.dumps(record) + '\n')
                            jsonl_file.flush()

                            now = time.monotonic()
                            if now - stats['last_print'] >= args.print_interval:
                                print(
                                    f'[AŞIM #{stats["violations"]}] t={stamp:.3f}s | '
                                    f'eklem={violated_str} | '
                                    f'teta1={t1_deg:.2f}° (hedef {args.target1_deg:.1f}°) | '
                                    f'teta2={t2_deg:.2f}° (hedef {args.target2_deg:.1f}°)'
                                )
                                stats['last_print'] = now

                    await websocket.send(json.dumps({'verdict': verdict}))
            except ConnectionClosed:
                pass

        print(
            f'Oracle dinleniyor: ws://{args.host}:{args.port} | '
            f'Topic: /{target_topic} | '
            f'Hedefler: {args.joint1_name}={args.target1_deg}°, '
            f'{args.joint2_name}={args.target2_deg}° (tol={args.tol_deg}°)'
        )
        print(f'İhlal kayıtları -> CSV: {args.csv_out} | JSONL: {args.jsonl_out}')

        async with websockets.serve(handler, args.host, args.port, ping_interval=None):
            await stop_event.wait()
    finally:
        if csv_file is not None:
            csv_file.close()
        if jsonl_file is not None:
            jsonl_file.close()
        print(
            f'\nKapatıldı. Kontrol edilen mesaj: {stats["total"]}, '
            f'kaydedilen aşım: {stats["violations"]}'
        )


def main():
    parser = argparse.ArgumentParser(
        description='TwoLink SCARA açı aşımı kaydedici ROSMonitoring WebSocket oracle'
    )
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8080)
    parser.add_argument('--topic', default=DEFAULT_TOPIC)
    parser.add_argument('--joint1-name', default='joint1')
    parser.add_argument('--joint2-name', default='joint2')
    parser.add_argument('--target1-deg', type=float, default=30.0)
    parser.add_argument('--target2-deg', type=float, default=30.0)
    parser.add_argument('--tol-deg', type=float, default=0.0)
    log_dir = '/home/baki/ros2_ws_master/ROSMonitoring_Logs'
    parser.add_argument('--csv-out', default=os.path.join(log_dir, 'overshoot_violations.csv'))
    parser.add_argument('--jsonl-out', default=os.path.join(log_dir, 'overshoot_violations.jsonl'))
    parser.add_argument('--print-interval', type=float, default=0.25)
    args = parser.parse_args()

    try:
        asyncio.run(run_oracle(args))
    except KeyboardInterrupt:
        pass


if __name__ == '__main__':
    main()