#!/usr/bin/env python3

# Copyright 2026 Dual Tachyon
# https://github.com/DualTachyon
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

import argparse
import struct
import sys
import time

try:
    import serial
except ImportError:
    sys.stderr.write('pyserial is required: pip install pyserial\n')
    sys.exit(1)

CALIBRATION_ADDR = 0x02F60000
CALIBRATION_SIZE = 2048
DEVICE_ADDR = 0x02FA0000
DEVICE_SIZE = 512

CHUNK = 32
FLUSH_UNIT = 1024
BLOCK_MASK = 0xFFFE0000
MARKER_OFFSET = 0x1FFE0
KALLOCATED = bytes([0x55, 0x55, 0xAA, 0xAA])
MARKER_PACKET_LEN = 32


class FlashError(Exception):
    pass


def build_update_packet(address, chunk):
    if len(chunk) != CHUNK:
        raise FlashError('internal error: chunk is %d bytes, expected %d' % (len(chunk), CHUNK))
    packet = b'\x01' + struct.pack('<I', address) + chunk
    # Checksum covers bytes 1..36 (address + payload), big-endian at 37-38.
    packet += struct.pack('<H', sum(packet[1:]) & 0xFFFF)
    packet += b'\x06'
    return packet


def read_bytes(conn, count, timeout, what):
    buf = b''
    deadline = time.monotonic() + timeout
    while len(buf) < count:
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise FlashError('timeout waiting for %s (got %d of %d bytes)'
                             % (what, len(buf), count))
        part = conn.read(count - len(buf))
        if part:
            buf += part
    return buf


def reset_input(conn):
    fn = getattr(conn, 'reset_input_buffer', None)
    if fn is not None:
        fn()


def open_link(port):
    try:
        return serial.Serial(port, baudrate=921600, timeout=1, write_timeout=5)
    except PermissionError:
        raise FlashError('cannot open %s: permission denied' % port)
    except OSError as e:
        raise FlashError('cannot open %s: %s' % (port, e))


def send_packet(conn, packet, address, timeout, retries=3):
    for attempt in range(retries + 1):
        conn.write(packet)
        try:
            ack = read_bytes(conn, 1, timeout, 'ACK for write to %#08X' % address)
        except FlashError:
            raise
        if ack == b'\x06':
            return
        if ack == b'\x15':
            sys.stderr.write('checksum NAK at %#08X, retry %d/%d\n' % (address, attempt + 1, retries))
            continue
        raise FlashError('unexpected ACK %#04X for write to %#08X' % (ack[0], address))
    raise FlashError('write to %#08X failed after %d attempts' % (address, retries + 1))


def enter_update_program(conn, timeout):
    reset_input(conn)
    conn.write(b'PROGRAM')
    first = read_bytes(conn, 1, timeout, 'PROGRAM reply')
    if first == b'\x06':
        return

    if first == b'Q':
        read_bytes(conn, 2, timeout, 'PROGRAM reply tail')
        raise FlashError('Radio is not in update mode! Power it off, hold PTT+PF2 while powering on, then run this again.')

    raise FlashError('unexpected PROGRAM reply: %r' % first)


def write_region(conn, address, data, timeout):
    total = len(data)
    for offset in range(0, total, CHUNK):
        chunk = data[offset:offset + CHUNK]
        send_packet(conn, build_update_packet(address + offset, chunk),
                    address + offset, timeout)
        sys.stdout.write('\r  %#08X..%#08X  %d/%d bytes' % (address, address + total - 1, offset + len(chunk), total))
        sys.stdout.flush()

    sys.stdout.write('\n')


def write_marker(conn, bank, timeout):
    data = b'\xFF' * (MARKER_PACKET_LEN - 4) + KALLOCATED
    address = bank + MARKER_OFFSET
    send_packet(conn, build_update_packet(address, data), address, timeout)


def exit_program(conn, timeout):
    conn.write(b'\x18')
    ack = read_bytes(conn, 1, timeout, 'EXIT_PROGRAM ack')
    if ack != b'\x06':
        raise FlashError('unexpected EXIT_PROGRAM ack: %r' % ack)


def load_blob(path, expected_size, name):
    try:
        with open(path, 'rb') as f:
            blob = f.read()
    except OSError as e:
        raise FlashError('cannot read %s: %s' % (path, e))
    if len(blob) != expected_size:
        raise FlashError('%s is %d bytes, expected exactly %d for %s region' % (path, len(blob), expected_size, name))

    return blob


def pad_to_flush_unit(data, unit):
    remainder = len(data) % unit
    if remainder:
        data += b'\xFF' * (unit - remainder)
    return data


def flash(calib_path, device_path, port, timeout):
    calib = load_blob(calib_path, CALIBRATION_SIZE, 'calibration')
    device = load_blob(device_path, DEVICE_SIZE, 'device-info')
    device_padded = pad_to_flush_unit(device, FLUSH_UNIT)

    conn = open_link(port)
    try:
        enter_update_program(conn, timeout)

        print('Writing calibration...')
        write_region(conn, CALIBRATION_ADDR, calib, timeout)
        print('  marking bank valid...')
        write_marker(conn, CALIBRATION_ADDR & BLOCK_MASK, timeout)

        print('Writing device-info...')
        write_region(conn, DEVICE_ADDR, device_padded, timeout)
        print('  marking bank valid...')
        write_marker(conn, DEVICE_ADDR & BLOCK_MASK, timeout)

        print('Finalising...')
        exit_program(conn, timeout)
    finally:
        conn.close()

    print('Done. Power-cycle the radio!')

    return 0


def main(argv=None):
    parser = argparse.ArgumentParser(description='Restore calibration and device-info blobs. The radio must be in update mode first: power off, hold PTT+PF2, power on.')
    parser.add_argument('port', help='serial port')
    parser.add_argument('calibration', help='calibration binary (%d bytes)' % CALIBRATION_SIZE)
    parser.add_argument('device', help='device-info binary (%d bytes)' % DEVICE_SIZE)
    parser.add_argument('--timeout', type=float, default=5.0, help='per-command timeout in seconds ' '(default: %(default)s)')
    args = parser.parse_args(argv)

    try:
        return flash(args.calibration, args.device, args.port, args.timeout)
    except FlashError as e:
        sys.stderr.write('error: %s\n' % e)
        return 1


if __name__ == '__main__':
    sys.exit(main())
