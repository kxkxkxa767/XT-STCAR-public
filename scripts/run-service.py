#!/usr/bin/env python3
"""Systemd console entry. Prefer the current LAN; PAN/local-only also work without CPE."""
import argparse
import ipaddress
import json
import os
from pathlib import Path
import subprocess
import time


def private_address(value):
    try:
        address = ipaddress.ip_address(value)
    except ValueError:
        return None
    return str(address) if address.version == 4 and address.is_private and not address.is_loopback and not address.is_unspecified else None


def lan_address():
    route = subprocess.run(['ip', '-j', '-4', 'route', 'get', '1.1.1.1'], capture_output=True, text=True)
    if route.returncode == 0:
        for row in json.loads(route.stdout):
            if address := private_address(row.get('prefsrc', row.get('src', ''))):
                return address
    # A local Bluetooth PAN needs no default Internet route.
    interfaces = json.loads(subprocess.check_output(['ip', '-j', '-4', 'address', 'show', 'scope', 'global'], text=True))
    interfaces.sort(key=lambda row: row.get('ifname') != 'btnap0')
    for interface in interfaces:
        for row in interface.get('addr_info', []):
            if address := private_address(row.get('local', '')):
                return address
    return None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('--show', action='store_true', help='print selected address without opening devices')
    args = parser.parse_args()
    if args.show:
        print(json.dumps({'loopback': '127.0.0.1', 'lan': lan_address(), 'motion_requested': False}))
        return
    base = Path.home() / 'xt-stcar-n10'
    release = Path(__file__).resolve().parent
    address = None
    for attempt in range(30):
        devices = json.loads(subprocess.check_output([str(release / 'route-engine'), 'peripherals'], timeout=5))['roles']
        devices_ready = all(devices[role]['state'] == 'present' for role in ('control', 'lidar'))
        try:
            address = lan_address()
        except (OSError, ValueError, subprocess.CalledProcessError):
            address = None
        if devices_ready:
            break
        if attempt == 29:
            raise RuntimeError('Vehicle devices did not appear')
        time.sleep(1)
    camera = devices['camera']['node'] or '/dev/xt-stcar/camera'
    lan = ['--lan-bind', address] if address else []
    os.execv('/usr/bin/python3', ['python3', '-u', str(release/'server.py'),
        '--bridge', str(release/'vehicle-bridge'), '--allow-reverse',
        '--bind', '127.0.0.1', *lan, '--port', '8081',
        '--camera', camera, '--output', str(base/'recordings'), '--access-file', str(base/'access.json')])


if __name__ == '__main__':
    main()
