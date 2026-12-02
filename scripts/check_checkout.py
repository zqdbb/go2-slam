"""Validate shipped source and map assets. Does not import ROS or contact Go2."""
import hashlib
import json
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
REQUIRED = (
    'go2-inspection-server/pyproject.toml',
    'go2-inspection-server/src/go2_inspection_server/app.py',
    'go2-localization/match_scan.py',
    'go2-localization/ros_snapshot.py',
    'go2-localization/requirements.txt',
    'go2-nav2-amcl-main/src/go2_inspection/go2_inspection/inspection_executor.py',
    'go2-nav2-amcl-main/src/base/go2_driver/package.xml',
    'go2-nav2-amcl-main/src/go2_perception/package.xml',
    'go2-nav2-amcl-main/config/safety_geometry.json',
    'maps/inspection/map_clean_metric.yaml',
    'maps/inspection/map_clean.pgm',
    'maps/inspection/SHA256SUMS',
)


def check(root=ROOT):
    errors = [f'Missing: {name}' for name in REQUIRED if not (root / name).is_file()]
    manifest = root / 'maps/inspection/SHA256SUMS'
    if manifest.exists():
        for line in manifest.read_text(encoding='utf-8').splitlines():
            if not line.strip():
                continue
            digest, name = line.split(None, 1)
            path = manifest.parent / name.strip()
            if not path.is_file() or hashlib.sha256(path.read_bytes()).hexdigest() != digest:
                errors.append(f'Map checksum mismatch: {name}')
    return errors


if __name__ == '__main__':
    errors = check()
    print(json.dumps({'checkout': str(ROOT), 'ok': not errors, 'errors': errors}, indent=2))
    raise SystemExit(bool(errors))
