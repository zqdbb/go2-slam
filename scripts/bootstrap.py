"""Install the PC tools in a new, repository-local environment. No robot access."""
import argparse
from pathlib import Path
import subprocess
import sys
import venv

ROOT = Path(__file__).resolve().parents[1]


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--api-only', action='store_true', help='Skip offline localization dependencies')
    args = parser.parse_args()
    if sys.version_info < (3, 11):
        parser.error('Python 3.11 or newer is required. Install it, then rerun this script.')
    environment = ROOT / '.venv'
    python = environment / ('Scripts/python.exe' if sys.platform == 'win32' else 'bin/python')
    if not python.exists():
        if environment.exists():
            parser.error('An incomplete or copied .venv exists. Rename it as a backup, then rerun.')
        venv.EnvBuilder(with_pip=True).create(environment)
    check = subprocess.run([str(python), '-c', 'import sys; assert sys.version_info >= (3, 11)'], check=False)
    if check.returncode:
        parser.error('The existing .venv is not usable. Rename it as a backup and recreate it here.')
    subprocess.run([str(python), '-m', 'pip', 'install', '-e', str(ROOT / 'go2-inspection-server') + '[dev]'], check=True)
    if not args.api_only:
        subprocess.run([str(python), '-m', 'pip', 'install', '-r', str(ROOT / 'go2-localization/requirements.txt')], check=True)
    subprocess.run([str(python), str(ROOT / 'scripts/check_checkout.py')], check=True)
    print('Ready. Start the API: python scripts/run_api.py')
    print('Offline API smoke test: .venv Python scripts/smoke_test.py')


if __name__ == '__main__':
    main()
