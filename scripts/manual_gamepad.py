"""Monitor Linux gamepads through evdev and legacy joydev, without blocking Qt."""

import base64
import fcntl
import os
from pathlib import Path
import platform
import shutil
import struct
import subprocess
import time

JOY = struct.Struct('=IhBB')
INPUT = struct.Struct('@llHHi')
ABSINFO = struct.Struct('=6i')
# Canonical slots: left/right sticks, triggers and directional pad.
ABS_AXES = {0: 0, 1: 1, 3: 2, 4: 3, 2: 4, 5: 5, 16: 6, 17: 7}
KEYS = {304: 'A', 305: 'B', 307: 'X', 308: 'Y', 310: 'LB', 311: 'RB',
        312: 'LT', 313: 'RT', 314: 'BACK', 315: 'START', 316: 'HOME',
        317: 'LS', 318: 'RS', 544: 'UP', 545: 'DOWN', 546: 'LEFT', 547: 'RIGHT'}


def ioctl_read(fd, number, size, group='E'):
    return fcntl.ioctl(fd, (2 << 30) | size << 16 | ord(group) << 8 | number, bytes(size))


class Device:
    def __init__(self, path):
        self.legacy = path.name.startswith('js')
        self.fd = os.open(path, os.O_RDONLY | os.O_NONBLOCK)
        self.axes = {}
        self.buttons = set()
        self.ranges = {}
        try:
            if self.legacy:
                self.name = ioctl_read(self.fd, 0x13, 128, 'j')
                self.axis_map = ioctl_read(self.fd, 0x32, 64, 'j')
                self.key_map = struct.unpack('=512H', ioctl_read(self.fd, 0x34, 1024, 'j'))
            else:
                bits = int.from_bytes(ioctl_read(self.fd, 0x21, 96), 'little')
                if not ((bits >> 288) & 0xffffffff):
                    raise ValueError('Not a joystick')
                self.name = ioctl_read(self.fd, 6, 128)
                for code in ABS_AXES:
                    try:
                        value, low, high, *_ = ABSINFO.unpack(ioctl_read(self.fd, 0x40 + code, ABSINFO.size))
                    except OSError:
                        continue
                    if high > low:
                        self.ranges[code] = (low, high)
                        self.axis(code, value)
            self.name = self.name.split(b'\0')[0].decode(errors='replace') or 'GAMEPAD'
        except Exception:
            os.close(self.fd)
            raise

    def axis(self, code, value):
        slot = ABS_AXES.get(code)
        if slot is None:
            return False
        if self.legacy:
            normalized = value / 32767
            if slot in (4, 5):
                normalized = (normalized + 1) / 2
        elif code in self.ranges:
            low, high = self.ranges[code]
            normalized = (value - low) / (high - low)
            if slot not in (4, 5):
                normalized = 2 * normalized - 1
        else:
            return False
        value = max(-1., min(1., normalized))
        self.axes[slot] = value if abs(value) > .15 else 0.
        return bool(self.axes[slot])

    def poll(self):
        active = False
        packet = JOY if self.legacy else INPUT
        while True:
            try:
                data = os.read(self.fd, packet.size * 64)
            except BlockingIOError:
                return active
            if not data:
                raise OSError('Disconnected')
            for event in packet.iter_unpack(data):
                initial = False
                if self.legacy:
                    _, value, kind, index = event
                    initial = bool(kind & 128)
                    kind &= 127
                    if kind == 2:
                        moved = self.axis(self.axis_map[index], value)
                        active |= moved and not initial
                        continue
                    code = self.key_map[index]
                else:
                    _, _, kind, code, value = event
                    if kind == 3:
                        active |= self.axis(code, value)
                        continue
                if kind == 1:
                    label = KEYS.get(code, f'B{code}')
                    if value:
                        self.buttons.add(label)
                        active |= not initial
                    else:
                        self.buttons.discard(label)


# Read XInput on the Windows host when WSL has no Linux gamepad interface.
WINDOWS_READER = """
$ErrorActionPreference = 'Stop'
Add-Type -TypeDefinition @'
using System.Runtime.InteropServices;
public class AtlasInput {
    [StructLayout(LayoutKind.Sequential)]
    public struct State {
        public uint packet;
        public ushort buttons;
        public byte lt, rt;
        public short lx, ly, rx, ry;
    }
    [DllImport("xinput1_4.dll")]
    public static extern uint XInputGetState(uint index, out State state);
}
'@
$slot = -1
while ($true) {
    $found = $false
    foreach ($i in 0..3) {
        if ($slot -ge 0 -and $i -ne $slot) { continue }
        $s = New-Object AtlasInput+State
        if ([AtlasInput]::XInputGetState($i, [ref]$s) -ne 0) { continue }
        $active = $s.buttons -ne 0 -or $s.lt -gt 38 -or $s.rt -gt 38
        foreach ($axis in $s.lx,$s.ly,$s.rx,$s.ry) {
            if ([Math]::Abs([int]$axis) -gt 4915) { $active = $true }
        }
        if ($slot -lt 0 -and $active) { $slot = $i }
        [Console]::WriteLine(($i,$s.buttons,$s.lt,$s.rt,$s.lx,$s.ly,$s.rx,$s.ry -join ' '))
        $found = $true
        if ($slot -ge 0) { break }
    }
    if (-not $found) { [Console]::WriteLine('-'); $slot = -1 }
    [Threading.Thread]::Sleep(35)
}
"""


class WindowsGamepad:
    name = 'Xbox / XInput (Windows)'
    button_names = ('UP', 'DOWN', 'LEFT', 'RIGHT', 'START', 'BACK', 'LS', 'RS',
                    'LB', 'RB', None, None, 'A', 'B', 'X', 'Y')

    def __init__(self, executable):
        encoded = base64.b64encode(WINDOWS_READER.encode('utf-16le')).decode()
        self.process = subprocess.Popen(
            [executable, '-NoProfile', '-NonInteractive', '-EncodedCommand', encoded],
            stdin=subprocess.DEVNULL, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL)
        os.set_blocking(self.process.stdout.fileno(), False)
        self.buffer = b''
        self.slot = None
        self.generation = 0
        self.last_seen = time.monotonic()
        self.buttons = set()
        self.axes = {}

    def close(self):
        self.process.terminate()
        self.process.stdout.close()
        try:
            self.process.wait(timeout=0.5)
        except subprocess.TimeoutExpired:
            self.process.kill()
            self.process.wait()

    def poll(self):
        if self.process.poll() is not None:
            raise OSError('Windows reader stopped')
        data = self.process.stdout.read()
        if data:
            *lines, self.buffer = (self.buffer + data).split(b'\n')
            for line in lines:
                if line.strip() == b'-':
                    if self.slot is not None:
                        self.generation += 1
                    self.slot = None
                    continue
                slot, mask, lt, rt, lx, ly, rx, ry = map(int, line.split())
                if self.slot not in (None, slot):
                    continue
                self.buttons = {label for bit, label in enumerate(self.button_names)
                                if label and mask & (1 << bit)}
                values = (lx / 32768, -ly / 32768, rx / 32768, -ry / 32768,
                          lt / 255, rt / 255)
                self.axes = {i: value if abs(value) > .15 else 0.
                             for i, value in enumerate(values)}
                if self.buttons or any(self.axes.values()):
                    self.slot = slot
                self.last_seen = time.monotonic()
        if self.slot is not None and time.monotonic() - self.last_seen > .5:
            self.generation += 1
            self.slot = None
        return self.slot is not None


class ManualGamepad:
    def __init__(self):
        self.windows = None
        self.windows_exe = (shutil.which('powershell.exe')
                            if 'microsoft' in platform.release().lower() else None)
        self.devices = {}
        self.selected = None
        self.next_scan = 0.
        self.armed = False

    def close(self):
        if self.windows:
            self.windows.close()
            self.windows = None
        for device in self.devices.values():
            os.close(device.fd)
        self.devices.clear()
        self.selected = None
        self.armed = False

    def sample(self, enabled):
        now = time.monotonic()
        if now >= self.next_scan:
            self.next_scan = now + 1
            override = os.getenv('ATLAS_GAMEPAD_DEVICE')
            root = Path('/dev/input')
            paths = [Path(override)] if override else sorted(root.glob('event*')) + sorted(root.glob('js*'))
            for path in paths:
                if path not in self.devices:
                    try:
                        self.devices[path] = Device(path)
                    except (OSError, ValueError):
                        continue
            if self.windows_exe and not override and not self.devices and not self.windows:
                try:
                    self.windows = WindowsGamepad(self.windows_exe)
                except OSError:
                    pass
        if self.windows:
            try:
                recognized = self.windows.poll()
            except OSError:
                recognized = False
                self.windows.close()
                if self.selected is self.windows:
                    self.selected = None
                    self.armed = False
                self.windows = None
            if recognized and self.selected is None:
                self.selected = self.windows
            elif self.windows and self.selected is self.windows and not recognized:
                self.selected = None
                self.armed = False

        for path, device in list(self.devices.items()):
            try:
                if device.poll() and self.selected is None:
                    self.selected = device
            except OSError:
                os.close(device.fd)
                del self.devices[path]
                if self.selected is device:
                    self.selected = None
                    self.armed = False

        if not self.selected or not enabled:
            self.armed = False
            return 0., 0.
        axes = self.selected.axes
        forward = 'RB' in self.selected.buttons
        reverse = 'LB' in self.selected.buttons
        if axes.get(0) == axes.get(1) == 0 and not (forward or reverse):
            self.armed = True
        if self.armed:
            drive = float(forward) - float(reverse) if forward or reverse else -axes[1]
            return drive, -axes[0]
        return 0., 0.
