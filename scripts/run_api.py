"""Run the inspection API on loopback, independent of the caller's directory."""
import argparse
import os
from pathlib import Path
import subprocess
import sys

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=8000)
    parser.add_argument('--data-dir', type=Path, default=ROOT / 'go2-inspection-server/data')
    args = parser.parse_args()
    python = ROOT / '.venv' / ('Scripts/python.exe' if sys.platform == 'win32' else 'bin/python')
    if not python.is_file():
        parser.error('Environment missing. Run: python scripts/bootstrap.py')
    environment = os.environ.copy()
    environment['GO2_INSPECTION_DATA'] = str(args.data_dir.resolve())
    command = [str(python), '-m', 'uvicorn', 'go2_inspection_server.app:app',
               '--host', args.host, '--port', str(args.port)]
    print(f'API docs: http://{args.host}:{args.port}/docs', flush=True)
    try:
        return subprocess.call(command, cwd=ROOT, env=environment)
    except KeyboardInterrupt:
        return 130


if __name__ == '__main__':
    raise SystemExit(main())
