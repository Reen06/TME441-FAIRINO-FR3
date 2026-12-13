"""Render one robot-LAN profile and run our observer in an existing local ROS image."""
import argparse
import ipaddress
import json
import os
from pathlib import Path
import re
import stat
import subprocess
import tempfile

ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / 'config/board.local.json'
KEY = ROOT / 'config/pair.key'
INTERFACES = {'pi': 'eth0', 'jetson': 'enP8p1s0'}


def validate(board, interfaces):
    role = board['role']
    if role not in INTERFACES or board['source'] not in ('replay', 'live'):
        raise ValueError('Choose pi or jetson and replay or live')
    if type(board['domain']) is not int or not 0 <= board['domain'] <= 100:
        raise ValueError('Use an isolated domain in the range 0–100')
    if not re.fullmatch(r'sha256:[0-9a-f]{64}', board['image']):
        raise ValueError('Use the full local ROS image ID')
    addresses = [ipaddress.IPv4Address(board[k]) for k in ('pi','jetson','controller')]
    allowed = ('10.0.0.0/8', '172.16.0.0/12', '192.168.0.0/16')
    if len(set(addresses)) != 3 or not all(any(a in ipaddress.ip_network(net)
                                              for net in allowed) for a in addresses):
        raise ValueError('Use three distinct private IPv4 addresses')
    for nic in interfaces:
        if nic['ifname'] != INTERFACES[role]:
            continue
        for item in nic['addr_info']:
            if item.get('local') == board[role]:
                network = ipaddress.ip_network(f"{item['local']}/{item['prefixlen']}", strict=False)
                if all(a in network and a not in (network.network_address, network.broadcast_address)
                       for a in addresses):
                    return
    raise ValueError('Check the active Ethernet interface, its IPv4 address and all three LAN addresses')


def profile(board):
    role = board['role']
    peer = 'pi' if role == 'jetson' else 'jetson'
    xml = (ROOT / 'config/fastdds.xml.in').read_text()
    return xml.replace('@LOCAL_IP@', board[role]).replace('@PEER_IP@', board[peer])


def command(board, xml, user):
    args = ['docker', 'run', '--rm', '--pull=never', '--name', 'tme441-fr3', '--init',
            '--network=host', '--read-only', '--cap-drop=ALL', '--security-opt=no-new-privileges',
            '--user', user, '--pids-limit=96', '--cpus=1', '--memory=256m', '--memory-swap=256m',
            '--tmpfs', '/tmp:rw,nosuid,nodev,size=32m', '--log-opt', 'max-size=5m',
            '--log-opt', 'max-file=2', '-e', 'HOME=/tmp', '-e', 'ROS_LOG_DIR=/tmp/ros-logs',
            '-e', 'PYTHONDONTWRITEBYTECODE=1', '-e', f"ROS_DOMAIN_ID={board['domain']}",
            '-e', 'RMW_IMPLEMENTATION=rmw_fastrtps_cpp', '-e', 'ROS_AUTOMATIC_DISCOVERY_RANGE=SYSTEM_DEFAULT',
            '-e', 'FASTRTPS_DEFAULT_PROFILES_FILE=/run/fr3/fastdds.xml']
    for src, dst in [(ROOT/'station', '/course/station'), (ROOT/'examples', '/course/examples'),
                     (xml, '/run/fr3/fastdds.xml'), (KEY, '/run/fr3/pair.key')]:
        args += ['--mount', f'type=bind,src={src},dst={dst},readonly']
    args += [board['image'], 'python3', '/course/station/ros_bridge.py',
             '--role', board['role'], '--source', board['source']]
    if board['role'] == 'pi' and board['source'] == 'live':
        args += ['--controller', board['controller']]
    return args


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument('--check', action='store_true', help='Check settings without starting a container')
    args = parser.parse_args()
    if os.getuid() == 0:
        raise SystemExit('Run as a regular user with access to Docker')
    board = json.loads(CONFIG.read_text())
    interfaces = json.loads(subprocess.check_output(['ip', '-j', '-4', 'address']))
    validate(board, interfaces)
    info = KEY.lstat()
    if (not stat.S_ISREG(info.st_mode) or info.st_uid != os.getuid()
            or info.st_mode & 0o077 or info.st_size != 32):
        raise ValueError('Use an owner-only 32-byte config/pair.key')
    image = subprocess.check_output(['docker', 'image', 'inspect', '--format', '{{.Id}}',
                                     board['image']], text=True).strip()
    if image != board['image']:
        raise ValueError('Unexpected local image ID')
    print('Preflight passed:', board['role'], board['source'], flush=True)
    if args.check:
        return
    with tempfile.TemporaryDirectory() as folder:
        xml = Path(folder) / 'fastdds.xml'
        xml.write_text(profile(board))
        subprocess.run(command(board, xml, f'{os.getuid()}:{os.getgid()}'), check=True)


if __name__ == '__main__':
    try:
        main()
    except (KeyError, ValueError, OSError, subprocess.CalledProcessError) as exc:
        raise SystemExit(f'FR3 station: {exc}')
