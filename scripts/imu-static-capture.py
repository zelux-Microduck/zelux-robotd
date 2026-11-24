#!/usr/bin/env python3
"""Read-only IMU capture: no UART access, config writes or motion commands."""
import json
import socket
import time


def capture(path='/run/robotd.sock', seconds=5):
    with socket.socket(socket.AF_UNIX, socket.SOCK_STREAM) as sock:
        sock.settimeout(3)
        sock.connect(path)
        sock.sendall(b'{"jsonrpc":"2.0","id":1,"method":"robot.subscribe","params":{}}\n')
        start = time.monotonic()
        last_print = -1
        last_stamp = None
        count = 0
        with sock.makefile('r', encoding='utf-8') as stream:
            while time.monotonic() - start < seconds:
                line = stream.readline()
                if not line:
                    raise RuntimeError('robotd disconnected')
                msg = json.loads(line)
                if msg.get('error'):
                    raise RuntimeError(str(msg['error']))
                if msg.get('method') != 'robot.state':
                    continue
                state = msg.get('params') or {}
                stamp = state.get('t_ns')
                if stamp is None or stamp == last_stamp:
                    continue
                last_stamp = stamp
                elapsed = time.monotonic() - start
                if elapsed - last_print < 0.2:
                    continue
                imu = state.get('imu') or {}
                safety = state.get('safety') or {}
                print(json.dumps(dict(t_s=round(elapsed, 3), t_ns=stamp,
                                      gravity=safety.get('gravity'),
                                      quaternion_wxyz=imu.get('quat'),
                                      gyro_rad_s=imu.get('gyro'),
                                      fallen=safety.get('fallen'))), flush=True)
                last_print = elapsed
                count += 1
        if not count:
            raise RuntimeError('no fresh robot.state samples received')


if __name__ == '__main__':
    try:
        capture()
    except (OSError, ValueError, RuntimeError) as error:
        raise SystemExit('IMU capture failed: ' + str(error))
