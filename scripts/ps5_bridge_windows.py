#!/usr/bin/env python3
"""Windows-side bridge: PS5 DualSense HID -> UDP for the WSL ROS2 node.

The PS5 controller is visible to Windows (HID VID_054C/PID_0CE6) but WSL2 does
not expose /dev/input/event* for it.  This script reads the raw DualSense USB
input report (report ID 0x01) with plain ctypes (no third-party Python packages)
and sends a small JSON state packet over UDP to the WSL-side
`scripts/tools/ps5_control_node.py`.

Run on Windows (PowerShell / cmd):
    python \\\\wsl.localhost\\Ubuntu-22.04\\home\\lsqy_robot\\quadruped_ros2_control\\scripts\\ps5_bridge_windows.py
or double-click / run `scripts\\run_ps5_bridge_windows.cmd` from the repo.

WSL host auto-detection uses `wsl.exe -d Ubuntu-22.04 hostname -I`; override
with --host <wsl-ip> or env PS5_WSL_HOST.  Default UDP port 39876.

DualSense USB input report layout (report id 0x01):
  [1] LX  [2] LY  [3] RX  [4] RY  [5] L2 axis  [6] R2 axis  [7] seq
  [8] buttons_low:  low nibble = dpad (0 up .. 7 up-left, 8 neutral),
                    high nibble = Square 0x10, Cross 0x20, Circle 0x40, Triangle 0x80
  [9] buttons_high: L1 0x01, R1 0x02, L2 0x04, R2 0x08,
                    Create 0x10, Menu/Options 0x20, L3 0x40, R3 0x80
  [10] buttons_misc: PS 0x01, Touchpad 0x02, Mute 0x04
Sticks are sent normalized: lx/rx +right, ly/ry +up; triggers 0..1.
"""
from __future__ import annotations

import argparse
import ctypes
import json
import os
import socket
import subprocess
import sys
import time
from ctypes import wintypes

# ---------------------------------------------------------------------------
# Windows SetupAPI / HID ctypes bindings (stdlib only)
# ---------------------------------------------------------------------------
setupapi = ctypes.WinDLL('setupapi', use_last_error=True)
hid = ctypes.WinDLL('hid', use_last_error=True)
kernel32 = ctypes.WinDLL('kernel32', use_last_error=True)

GUID = ctypes.c_ubyte * 16
INVALID_HANDLE_VALUE = ctypes.c_void_p(-1).value
DIGCF_PRESENT = 0x2
DIGCF_DEVICEINTERFACE = 0x10


class SP_DEVICE_INTERFACE_DATA(ctypes.Structure):
    _fields_ = [('cbSize', wintypes.DWORD), ('InterfaceClassGuid', GUID),
                ('Flags', wintypes.DWORD), ('Reserved', ctypes.c_void_p)]


class SP_DEVICE_INTERFACE_DETAIL_DATA_W(ctypes.Structure):
    _fields_ = [('cbSize', wintypes.DWORD), ('DevicePath', wintypes.WCHAR * 1)]


class HIDD_ATTRIBUTES(ctypes.Structure):
    _fields_ = [('Size', wintypes.ULONG), ('VendorID', wintypes.USHORT),
                ('ProductID', wintypes.USHORT), ('VersionNumber', wintypes.USHORT)]


class HIDP_CAPS(ctypes.Structure):
    _fields_ = [('Usage', wintypes.USHORT), ('UsagePage', wintypes.USHORT),
                ('InputReportByteLength', wintypes.USHORT), ('OutputReportByteLength', wintypes.USHORT),
                ('FeatureReportByteLength', wintypes.USHORT), ('Reserved', wintypes.USHORT * 17),
                ('NumberLinkCollectionNodes', wintypes.USHORT), ('NumberInputButtonCaps', wintypes.USHORT),
                ('NumberInputValueCaps', wintypes.USHORT), ('NumberInputDataIndices', wintypes.USHORT),
                ('NumberOutputButtonCaps', wintypes.USHORT), ('NumberOutputValueCaps', wintypes.USHORT),
                ('NumberOutputDataIndices', wintypes.USHORT), ('NumberFeatureButtonCaps', wintypes.USHORT),
                ('NumberFeatureValueCaps', wintypes.USHORT), ('NumberFeatureDataIndices', wintypes.USHORT)]


setupapi.SetupDiGetClassDevsW.argtypes = [ctypes.POINTER(GUID), wintypes.LPCWSTR, wintypes.HWND, wintypes.DWORD]
setupapi.SetupDiGetClassDevsW.restype = ctypes.c_void_p
setupapi.SetupDiEnumDeviceInterfaces.argtypes = [ctypes.c_void_p, ctypes.c_void_p, ctypes.POINTER(GUID), wintypes.DWORD, ctypes.POINTER(SP_DEVICE_INTERFACE_DATA)]
setupapi.SetupDiEnumDeviceInterfaces.restype = wintypes.BOOL
setupapi.SetupDiGetDeviceInterfaceDetailW.argtypes = [ctypes.c_void_p, ctypes.POINTER(SP_DEVICE_INTERFACE_DATA), ctypes.POINTER(SP_DEVICE_INTERFACE_DETAIL_DATA_W), wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
setupapi.SetupDiGetDeviceInterfaceDetailW.restype = wintypes.BOOL
setupapi.SetupDiDestroyDeviceInfoList.argtypes = [ctypes.c_void_p]
setupapi.SetupDiDestroyDeviceInfoList.restype = wintypes.BOOL

hid.HidD_GetHidGuid.argtypes = [ctypes.POINTER(GUID)]
hid.HidD_GetAttributes.argtypes = [ctypes.c_void_p, ctypes.POINTER(HIDD_ATTRIBUTES)]
hid.HidD_GetAttributes.restype = wintypes.BOOL
hid.HidD_GetPreparsedData.argtypes = [ctypes.c_void_p, ctypes.POINTER(ctypes.c_void_p)]
hid.HidD_GetPreparsedData.restype = wintypes.BOOL
hid.HidD_FreePreparsedData.argtypes = [ctypes.c_void_p]
hid.HidD_FreePreparsedData.restype = wintypes.BOOL
hid.HidP_GetCaps.argtypes = [ctypes.c_void_p, ctypes.POINTER(HIDP_CAPS)]
hid.HidP_GetCaps.restype = ctypes.c_ulong
hid.HidD_GetProductString.argtypes = [ctypes.c_void_p, ctypes.c_void_p, wintypes.ULONG]
hid.HidD_GetProductString.restype = wintypes.BOOL

kernel32.CreateFileW.argtypes = [wintypes.LPCWSTR, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p, wintypes.DWORD, wintypes.DWORD, ctypes.c_void_p]
kernel32.CreateFileW.restype = ctypes.c_void_p
kernel32.CloseHandle.argtypes = [ctypes.c_void_p]
kernel32.CloseHandle.restype = wintypes.BOOL
kernel32.ReadFile.argtypes = [ctypes.c_void_p, ctypes.c_void_p, wintypes.DWORD, ctypes.POINTER(wintypes.DWORD), ctypes.c_void_p]
kernel32.ReadFile.restype = wintypes.BOOL


def get_hid_paths():
    """Enumerate present HID device interface paths."""
    guid = GUID()
    hid.HidD_GetHidGuid(ctypes.byref(guid))
    handle_set = setupapi.SetupDiGetClassDevsW(
        ctypes.byref(guid), None, None, DIGCF_PRESENT | DIGCF_DEVICEINTERFACE)
    if handle_set == INVALID_HANDLE_VALUE:
        raise OSError('SetupDiGetClassDevsW failed: %d' % ctypes.get_last_error())
    paths = []
    index = 0
    while True:
        iface = SP_DEVICE_INTERFACE_DATA()
        iface.cbSize = ctypes.sizeof(iface)
        if not setupapi.SetupDiEnumDeviceInterfaces(
                handle_set, None, ctypes.byref(guid), index, ctypes.byref(iface)):
            break
        index += 1
        required = wintypes.DWORD(0)
        setupapi.SetupDiGetDeviceInterfaceDetailW(
            handle_set, ctypes.byref(iface), None, 0, ctypes.byref(required), None)
        if required.value == 0:
            continue
        buf = ctypes.create_string_buffer(required.value)
        detail = ctypes.cast(buf, ctypes.POINTER(SP_DEVICE_INTERFACE_DETAIL_DATA_W))
        detail.contents.cbSize = ctypes.sizeof(SP_DEVICE_INTERFACE_DETAIL_DATA_W)
        if setupapi.SetupDiGetDeviceInterfaceDetailW(
                handle_set, ctypes.byref(iface), detail, required.value, ctypes.byref(required), None):
            paths.append(ctypes.wstring_at(ctypes.addressof(buf) + 4))
    setupapi.SetupDiDestroyDeviceInfoList(handle_set)
    return paths


def open_gamepad(vid, pid):
    """Return (handle, path, product_name, caps) for the HID gamepad interface."""
    want_vid = 'vid_%04x' % vid
    want_pid = 'pid_%04x' % pid
    for path in get_hid_paths():
        low = path.lower()
        if want_vid not in low or want_pid not in low:
            continue
        handle = kernel32.CreateFileW(
            path, 0x80000000 | 0x40000000, 0x3, None, 3, 0, None)
        if handle == INVALID_HANDLE_VALUE:
            continue
        attrs = HIDD_ATTRIBUTES()
        attrs.Size = ctypes.sizeof(attrs)
        if not hid.HidD_GetAttributes(handle, ctypes.byref(attrs)):
            kernel32.CloseHandle(handle)
            continue
        if attrs.VendorID != vid or attrs.ProductID != pid:
            kernel32.CloseHandle(handle)
            continue
        pre = ctypes.c_void_p()
        caps = HIDP_CAPS()
        ok = hid.HidD_GetPreparsedData(handle, ctypes.byref(pre))
        if ok:
            hid.HidP_GetCaps(pre, ctypes.byref(caps))
            hid.HidD_FreePreparsedData(pre)
        # Game Pad usage (Generic Desktop / Game Pad) and a full input report.
        if not ok or caps.UsagePage != 0x01 or caps.Usage != 0x05 or caps.InputReportByteLength < 16:
            kernel32.CloseHandle(handle)
            continue
        name_buf = ctypes.create_unicode_buffer(256)
        hid.HidD_GetProductString(handle, name_buf, 512)
        return handle, path, name_buf.value or 'DualSense', caps
    return None, None, None, None


def clamp(v, lo=-1.0, hi=1.0):
    return max(lo, min(hi, v))


def axis_signed(raw, invert=False):
    """DualSense stick byte (0..255, 128 center) -> [-1, 1], +right/+up."""
    v = (raw - 128) / 127.5
    return clamp(-v if invert else v)


def button_names(buttons_low, buttons_high, buttons_misc, dpad):
    names = []
    if dpad < 8:
        names.append(['D-pad up', 'D-pad up-right', 'D-pad right', 'D-pad down-right',
                      'D-pad down', 'D-pad down-left', 'D-pad left', 'D-pad up-left'][dpad])
    if buttons_low & 0x10:
        names.append('Square')
    if buttons_low & 0x20:
        names.append('Cross(X)')
    if buttons_low & 0x40:
        names.append('Circle(O)')
    if buttons_low & 0x80:
        names.append('Triangle')
    if buttons_high & 0x01:
        names.append('L1')
    if buttons_high & 0x02:
        names.append('R1')
    if buttons_high & 0x04:
        names.append('L2')
    if buttons_high & 0x08:
        names.append('R2')
    if buttons_high & 0x10:
        names.append('Create')
    if buttons_high & 0x20:
        names.append('Options')
    if buttons_high & 0x40:
        names.append('L3')
    if buttons_high & 0x80:
        names.append('R3')
    if buttons_misc & 0x01:
        names.append('PS')
    if buttons_misc & 0x02:
        names.append('Touchpad')
    if buttons_misc & 0x04:
        names.append('Mute')
    return names


def detect_wsl_host():
    env = os.environ.get('PS5_WSL_HOST')
    if env:
        return env.strip()
    try:
        out = subprocess.check_output(
            ['wsl.exe', '-d', 'Ubuntu-22.04', 'hostname', '-I'], timeout=8)
        text = out.decode('utf-16-le', errors='ignore') if b'\x00' in out else out.decode('utf-8', errors='ignore')
        for token in text.split():
            if '.' in token and ':' not in token:
                return token
    except Exception as exc:  # noqa: BLE001 - diagnostics only
        print('WSL IP auto-detect failed:', exc, file=sys.stderr)
    return None


def main():
    parser = argparse.ArgumentParser(description='PS5 DualSense HID -> WSL UDP bridge')
    parser.add_argument('--host', default=None, help='WSL IP (default: auto via wsl.exe hostname -I)')
    parser.add_argument('--port', type=int, default=39876, help='UDP port (default: 39876)')
    parser.add_argument('--hz', type=float, default=60.0, help='UDP send rate (default: 60 Hz)')
    parser.add_argument('--seconds', type=float, default=0.0, help='optional run duration for testing (0 = forever)')
    parser.add_argument('--vid', type=lambda s: int(s, 0), default=0x054C)
    parser.add_argument('--pid', type=lambda s: int(s, 0), default=0x0CE6)
    parser.add_argument('--quiet-buttons', action='store_true', help='do not print button changes')
    args = parser.parse_args()

    host = args.host or detect_wsl_host()
    if not host:
        print('ERROR: cannot determine WSL IP; pass --host <wsl-ip> (run `hostname -I` in WSL).', file=sys.stderr)
        return 2
    try:
        target_ip = socket.gethostbyname(host)
    except OSError:
        target_ip = host
    sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
    print('PS5 bridge: DualSense VID:%04x PID:%04x -> UDP %s:%d (%.0f Hz)' %
          (args.vid, args.pid, target_ip, args.port, args.hz), flush=True)
    print('Start on WSL first:  bash scripts/run_ps5_joystick.sh  (or run_ps5_control.sh for split mode)', flush=True)
    print('Mapping: left stick = vx/vy, right stick X = rz; '
          'L2+X = StandUp when PASSIVE/FIXEDDOWN, FIXEDDOWN (down) when RL; '
          'L2+O = PASSIVE, L2+Square = FIXEDDOWN, L2+Triangle = cancel StandUp', flush=True)

    started = time.monotonic()
    last_send = 0.0
    seq = 0
    print_mode = not args.quiet_buttons
    while True:
        if args.seconds > 0 and time.monotonic() - started >= args.seconds:
            break
        handle, path, product, caps = open_gamepad(args.vid, args.pid)
        if handle is None:
            print('Waiting for DualSense (VID:%04x PID:%04x) ...' % (args.vid, args.pid), flush=True)
            time.sleep(1.0)
            continue
        print('Connected:', product, '|', path, flush=True)
        buf = ctypes.create_string_buffer(512)
        count = wintypes.DWORD(0)
        prev_buttons = None
        prev_dpad = None
        last_debug = 0.0
        try:
            while True:
                if args.seconds > 0 and time.monotonic() - started >= args.seconds:
                    break
                if not kernel32.ReadFile(handle, buf, 512, ctypes.byref(count), None):
                    print('ReadFile failed (controller unplugged?) err=%d; reconnecting...' % ctypes.get_last_error(), flush=True)
                    break
                data = buf.raw[:count.value]
                if len(data) < 11 or data[0] != 0x01:
                    continue
                lx = axis_signed(data[1])                  # +right
                ly = axis_signed(data[2], invert=True)     # +up / forward
                rx = axis_signed(data[3])                  # +right
                ry = axis_signed(data[4], invert=True)     # +up
                l2 = data[5] / 255.0
                r2 = data[6] / 255.0
                sensors = data[7]
                buttons_low = data[8]
                buttons_high = data[9]
                buttons_misc = data[10]
                dpad = buttons_low & 0x0F
                now = time.monotonic()
                if now - last_send >= 1.0 / max(1.0, args.hz):
                    payload = {
                        'seq': seq, 't': round(now, 4),
                        'lx': round(lx, 4), 'ly': round(ly, 4),
                        'rx': round(rx, 4), 'ry': round(ry, 4),
                        'l2': round(l2, 4), 'r2': round(r2, 4),
                        'b': buttons_low, 'bh': buttons_high, 'bm': buttons_misc,
                        'dpad': dpad, 'sensor_seq': sensors,
                    }
                    sock.sendto(json.dumps(payload, separators=(',', ':')).encode('ascii'), (target_ip, args.port))
                    last_send = now
                    seq += 1
                if print_mode and (buttons_low != prev_buttons or dpad != prev_dpad or now - last_debug > 2.0):
                    names = button_names(buttons_low, buttons_high, buttons_misc, dpad)
                    print('[PS5] buttons=%s | sticks lx=%+.2f ly=%+.2f rx=%+.2f ry=%+.2f | L2=%.2f R2=%.2f' %
                          (','.join(names) if names else 'none', lx, ly, rx, ry, l2, r2), flush=True)
                    prev_buttons = buttons_low
                    prev_dpad = dpad
                    last_debug = now
        except KeyboardInterrupt:
            print('\nPS5 bridge stopped.', flush=True)
            return 0
        finally:
            kernel32.CloseHandle(handle)
        if args.seconds > 0 and time.monotonic() - started >= args.seconds:
            break
        time.sleep(0.5)
    print('PS5 bridge finished.', flush=True)
    return 0


if __name__ == '__main__':
    raise SystemExit(main())
