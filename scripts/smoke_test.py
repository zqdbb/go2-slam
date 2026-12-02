"""Test a fresh, isolated API instance. No robot or existing task database is used."""
import json
import os
from pathlib import Path
import socket
import subprocess
import sys
import tempfile
import time
from urllib.request import urlopen

ROOT = Path(__file__).resolve().parents[1]


def main():
    with socket.socket() as probe:
        probe.bind(('127.0.0.1', 0))
        port = probe.getsockname()[1]
    with tempfile.TemporaryDirectory(prefix='go2-api-smoke-') as temp:
        environment = os.environ.copy()
        environment['GO2_INSPECTION_DATA'] = str(Path(temp) / 'data')
        with (Path(temp) / 'server.log').open('w+', encoding='utf-8') as log:
            process = subprocess.Popen(
                [sys.executable, '-m', 'uvicorn', 'go2_inspection_server.app:app',
                 '--host', '127.0.0.1', '--port', str(port)],
                cwd=temp, env=environment, stdout=log, stderr=subprocess.STDOUT)
            base = f'http://127.0.0.1:{port}'
            try:
                for _ in range(100):
                    if process.poll() is not None:
                        raise RuntimeError('API exited before becoming ready')
                    try:
                        with urlopen(base + '/health', timeout=0.3) as response:
                            if json.load(response)['status'] == 'ok':
                                break
                    except OSError:
                        time.sleep(0.1)
                else:
                    raise RuntimeError('API startup timed out')
                subprocess.run([sys.executable, str(ROOT / 'go2-inspection-server/scripts/simulate_robot.py'),
                                '--base-url', base], cwd=temp, check=True)
                assert (Path(temp) / 'data/inspection.db').is_file()
                assert list((Path(temp) / 'data/images').iterdir())
                print('PASS: fresh database, task states, image upload and robot status; no robot connection.')
            except Exception:
                log.flush()
                log.seek(0)
                print(log.read(), file=sys.stderr)
                raise
            finally:
                if sys.platform == 'win32' and process.poll() is None:
                    # The Windows venv launcher has a child Python process holding SQLite.
                    # Stop this test's process tree, not unrelated API listeners.
                    subprocess.run(['taskkill', '/PID', str(process.pid), '/T', '/F'],
                                   stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL, check=True)
                else:
                    process.terminate()
                try:
                    process.wait(timeout=5)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=5)


if __name__ == '__main__':
    main()
