"""Fetch the pinned official URDF/meshes for optional offline geometry auditing."""
import argparse
from pathlib import Path
import subprocess

ROOT = Path(__file__).resolve().parents[1]
REVISION = '15ebe53f4cd77e7d745ae83b9d7ff90e685e8998'


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--dest', type=Path, default=ROOT / 'third-party/unitree_ros')
    args = parser.parse_args()
    dest = args.dest.resolve()
    if dest.exists():
        revision = subprocess.check_output(['git', '-C', str(dest), 'rev-parse', 'HEAD'], text=True).strip()
        if revision != REVISION:
            parser.error('Existing model checkout has a different revision; choose a new --dest.')
        if subprocess.check_output(['git', '-C', str(dest), 'status', '--porcelain'], text=True).strip():
            parser.error('Existing model checkout is modified; choose a new --dest.')
    else:
        subprocess.run(['git', 'clone', '--filter=blob:none', '--no-checkout',
                        'https://github.com/unitreerobotics/unitree_ros.git', str(dest)], check=True)
        subprocess.run(['git', '-C', str(dest), 'sparse-checkout', 'set', 'robots/go2_description'], check=True)
        subprocess.run(['git', '-C', str(dest), 'checkout', '--detach', REVISION], check=True)
    expected = dest / 'robots/go2_description/urdf/go2_description.urdf'
    if not expected.is_file():
        parser.error('Model checkout is incomplete; choose a new --dest and retry.')
    print(f'Model ready: {expected}')


if __name__ == '__main__':
    main()
