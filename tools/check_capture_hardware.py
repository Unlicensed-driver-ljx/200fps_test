#!/usr/bin/env python3
"""Read-only startup check for the single XDMA capture card on this host."""
import json
import mmap
from pathlib import Path
import re
import struct
import sys


def check():
    devices = [p for p in Path('/sys/bus/pci/drivers/xdma').iterdir()
               if re.fullmatch(r'[0-9a-f]{4}:[0-9a-f]{2}:[0-9a-f]{2}\.[0-7]', p.name)]
    if len(devices) != 1:
        raise RuntimeError(f'expected one XDMA card, found {len(devices)}')
    device = devices[0].resolve()
    config = (device / 'config').read_bytes()[:64]
    if len(config) != 64:
        raise RuntimeError('PCI configuration is unreadable')
    vendor, product, command = struct.unpack_from('<HHH', config)
    if (vendor, product) != (0x10ee, 0x7024):
        raise RuntimeError(f'unexpected PCI device {vendor:04x}:{product:04x}')
    if command & 0x6 != 0x6:
        raise RuntimeError(f'PCI memory/bus mastering disabled: command=0x{command:04x}')
    with open('/dev/xdma0_user', 'r+b', buffering=0) as handle:
        with mmap.mmap(handle.fileno(), 0x100000, access=mmap.ACCESS_READ) as registers:
            values = {hex(offset): struct.unpack_from('<I', registers, offset)[0]
                      for offset in (0x34, 0x38, 0x50004, 0x60000)}
    if any(value == 0xffffffff for value in values.values()):
        raise RuntimeError('FPGA register reads returned 0xffffffff; stop and check PCIe')
    print('[HARDWARE-CHECK] ' + json.dumps({
        'pci_device': device.name, 'pci_command': hex(command),
        'registers': {key: hex(value) for key, value in values.items()}, 'status': 'PASS'}))


if __name__ == '__main__':
    try:
        check()
    except (OSError, ValueError, RuntimeError) as error:
        print(f'[HARDWARE-CHECK] FAIL: {error}', file=sys.stderr)
        sys.exit(4)
