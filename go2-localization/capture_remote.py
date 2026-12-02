"""Read-only map and ROS capture. Password is prompted, never persisted."""
import argparse
import base64
import getpass
import json
from pathlib import Path, PurePosixPath
import shlex
import time

import paramiko
import yaml


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--host', required=True, help='Go2 hostname or Tailscale address')
    parser.add_argument('--user', default='unitree')
    parser.add_argument('--container', default='go2-sensing-real')
    parser.add_argument('--remote-maps', default='/home/unitree/go2_maps')
    parser.add_argument('--remote-project', default='/home/unitree/go2-slam-real/go2-nav2-amcl-main')
    parser.add_argument('--out', required=True)
    parser.add_argument('--snapshot-only', action='store_true')
    parser.add_argument('--no-clouds', action='store_true')
    args = parser.parse_args()
    out = Path(args.out)
    out.mkdir(parents=True, exist_ok=False)
    password = getpass.getpass('Go2 SSH password: ')
    ssh = paramiko.SSHClient()
    known_hosts = Path.home() / '.ssh' / 'known_hosts'
    if not known_hosts.is_file():
        parser.error('SSH host key missing. Connect with ssh first and verify the robot host key.')
    ssh.load_host_keys(str(known_hosts))
    ssh.connect(args.host, username=args.user, password=password,
                look_for_keys=False, allow_agent=False, timeout=12,
                auth_timeout=15, banner_timeout=15)
    try:
        with ssh.open_sftp() as sftp:
            for name in (() if args.snapshot_only else ('map_clean_metric',)):
                remote = PurePosixPath(args.remote_maps) / (name + '.yaml')
                sftp.get(str(remote), str(out / remote.name))
                meta = yaml.safe_load((out / remote.name).read_text(encoding='utf-8'))
                remote_image = PurePosixPath(meta['image'])
                if not remote_image.is_absolute():
                    remote_image = remote.parent / remote_image
                sftp.get(str(remote_image), str(out / remote_image.name))
                # Keep the downloaded YAML usable even if the robot used an absolute image path.
                meta['image'] = remote_image.name
                (out / remote.name).write_text(yaml.safe_dump(meta), encoding='utf-8')
            configs = {
                'nav2_params.yaml': 'src/go2_navigation2/config/nav2_params.yaml',
                'mapper_params_online_async.yaml': 'src/go2_slam/config/mapper_params_online_async.yaml',
                'pointcloud_to_laserscan_node.cpp': 'src/go2_perception/src/pointcloud_to_laserscan_node.cpp',
            }
            for local, suffix in ({} if args.snapshot_only else configs).items():
                sftp.get(str(PurePosixPath(args.remote_project) / suffix),
                         str(out / local))
        print('Capture configuration ready.', flush=True)
        source = Path(__file__).with_name('ros_snapshot.py').read_bytes()
        encoded = base64.b64encode(source).decode('ascii')
        code = 'import base64,os;os.environ["COLLECT_CLOUDS"]='+repr('0' if args.no_clouds else '1')+';exec(base64.b64decode(' + repr(encoded) + '))'
        shell = ('source /opt/ros/humble/setup.bash; '
                 'source /opt/unitree_ws/install/setup.bash; '
                 'source /opt/go2_ws/install/setup.bash; '
                 'exec /usr/bin/python3 -c ' + shlex.quote(code))
        command = ('sudo -S -p "" docker exec ' + shlex.quote(args.container) + ' bash -lc '
                   + shlex.quote(shell))
        stdin, stdout, stderr = ssh.exec_command(command, timeout=65)
        stdin.write(password + '\n')
        stdin.flush()
        stdin.channel.shutdown_write()
        channel = stdout.channel
        received, received_errors = bytearray(), bytearray()
        deadline = time.monotonic() + 65
        while True:
            while channel.recv_ready():
                received.extend(channel.recv(65536))
            while channel.recv_stderr_ready():
                received_errors.extend(channel.recv_stderr(65536))
            if channel.exit_status_ready() and not channel.recv_ready() and not channel.recv_stderr_ready():
                break
            if time.monotonic() > deadline:
                channel.close()
                raise TimeoutError('Read-only capture timed out')
            time.sleep(0.05)
        data = received.decode('utf-8', errors='replace')
        errors = received_errors.decode('utf-8', errors='replace')
        status = stdout.channel.recv_exit_status()
        (out / 'capture_stdout.txt').write_text(data, encoding='utf-8')
        (out / 'capture_stderr.txt').write_text(errors, encoding='utf-8')
        if status != 0:
            raise RuntimeError('Capture failed: ' + errors[-2500:])
        marker = 'SNAPSHOT_JSON='
        payload = next(line[len(marker):] for line in data.splitlines() if line.startswith(marker))
        snapshot = json.loads(payload)
        (out / 'snapshot.json').write_text(json.dumps(snapshot, indent=2), encoding='utf-8')
        print(json.dumps({k: v for k, v in snapshot.items() if k not in ('scans', 'odom', 'topics', 'clouds')}, indent=2))
        print('Captured scans:', len(snapshot['scans']), 'Saved:', out, flush=True)
    finally:
        ssh.close()


if __name__ == '__main__':
    main()
