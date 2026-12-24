"""Resolve the lab's Linux tool aliases to Windows USB serial ports."""
import os

from serial.tools import list_ports


# Keep these identities in sync with udev/99-forcen.rules.
TOOL_USB_IDS = {
    '400906': (0x0483, 0x5740, '2084358A4242'),
    '420906': (0x0483, 0x5740, '206B35894242'),
    '400972': (0x0483, 0x5740, '209F35894242'),
    '400872': (0x0483, 0x5740, '205D358E4242'),
    '400806': (0x2E8A, 0x000A, 'E6632891E3474727'),
    '420949': (0x2E8A, 0x000A, 'E6632891E3643425'),
}


def default_port():
    return '/dev/400906' if os.name == 'nt' else '/dev/ttyACM0'


def resolve_port(port):
    """Keep explicit ports; on Windows find exactly one matching lab tool."""
    if os.name != 'nt':
        return port
    tool = port.removeprefix('/dev/')
    if tool not in TOOL_USB_IDS:
        if port.startswith('/dev/'):
            raise ValueError(f'{port} is a Linux device path; use a Windows COM port or lab tool alias')
        return port
    identity = TOOL_USB_IDS[tool]
    matches = [p.device for p in list_ports.comports()
               if (p.vid, p.pid, p.serial_number) == identity]
    if len(matches) != 1:
        raise ValueError(
            f'{tool}: expected one USB sensor with serial {identity[2]}, '
            f'found {len(matches)}. Connect the tool or specify --port COM<number>.')
    return matches[0]
