#!/usr/bin/env python3
"""TCP-to-USB CDC-ACM bridge for A64CoreMonitor EL2 GDB stub.

Bridges a local TCP port (default 127.0.0.1:1234) to the EL2 USB CDC-ACM
Port 0 serial device so LLDB (`gdb-remote 127.0.0.1:1234`) or GDB
(`target remote 127.0.0.1:1234`) can attach seamlessly with zero external
Python dependencies.

Copyright (c) 2026, A64Core Contributors. All rights reserved.
SPDX-License-Identifier: BSD-3-Clause
"""

import argparse
import errno
import glob
import os
import select
import socket
import sys
import termios
import time


def auto_detect_ports():
    """Return sorted candidate (gdb_port, log_port) paths for A64Core CDC-ACM."""
    patterns = [
        "/dev/cu.usbmodemA64C*",
        "/dev/ttyACM*",
    ]
    matches = []
    for pat in patterns:
        matches.extend(sorted(glob.glob(pat)))
    if not matches:
        return None, None
    gdb_port = matches[0]
    log_port = matches[1] if len(matches) > 1 else None
    return gdb_port, log_port


def open_serial_raw(path):
    """Open serial device in pure non-blocking raw mode."""
    fd = os.open(path, os.O_RDWR | os.O_NOCTTY | os.O_NONBLOCK)
    try:
        attrs = termios.tcgetattr(fd)
        # Input flags: disable break, CR/NL translation, parity, flow control
        attrs[0] = 0
        # Output flags: disable post-processing
        attrs[1] = 0
        # Control flags: 8N1, local, enable receiver
        attrs[2] = (attrs[2] & ~(termios.CSIZE | termios.PARENB | termios.CSTOPB)) | (
            termios.CS8 | termios.CLOCAL | termios.CREAD
        )
        # Local flags: disable canonical mode, echo, signals
        attrs[3] = 0
        # 115200 baud (CDC-ACM ignores baud, but valid speed is required by termios)
        attrs[4] = termios.B115200
        attrs[5] = termios.B115200
        attrs[6][termios.VMIN] = 0
        attrs[6][termios.VTIME] = 0
        termios.tcsetattr(fd, termios.TCSANOW, attrs)
        termios.tcflush(fd, termios.TCIOFLUSH)
    except Exception:
        os.close(fd)
        raise
    return fd


def write_all_fd(fd, data):
    """Write all bytes to a non-blocking file descriptor."""
    view = memoryview(data)
    written = 0
    while written < len(data):
        try:
            n = os.write(fd, view[written:])
            if n <= 0:
                raise OSError("short write to serial")
            written += n
        except BlockingIOError:
            select.select([], [fd], [], 0.2)
        except OSError as exc:
            if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                select.select([], [fd], [], 0.2)
            else:
                raise


def bridge_session(client_sock, serial_path, verbose=False):
    """Bridge one TCP debugger client to the target USB CDC-ACM GDB port."""
    client_sock.setblocking(False)
    try:
        client_sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
    except OSError:
        pass

    ser_fd = open_serial_raw(serial_path)
    print(f"[bridge] Connected TCP client <-> {serial_path}", flush=True)

    try:
        while True:
            rlist, _, _ = select.select([client_sock, ser_fd], [], [], 0.5)

            if client_sock in rlist:
                try:
                    data = client_sock.recv(4096)
                except BlockingIOError:
                    data = b""
                if not data:
                    print("[bridge] TCP debugger disconnected", flush=True)
                    return
                if verbose:
                    print(f"[H->T] {data!r}", flush=True)
                write_all_fd(ser_fd, data)

            if ser_fd in rlist:
                try:
                    data = os.read(ser_fd, 4096)
                except BlockingIOError:
                    data = b""
                except OSError as exc:
                    if exc.errno in (errno.EAGAIN, errno.EWOULDBLOCK):
                        data = b""
                    else:
                        print(f"[bridge] Serial error: {exc}", flush=True)
                        return
                if not data:
                    print("[bridge] Serial EOF (target disconnected/reset)", flush=True)
                    return
                if verbose:
                    print(f"[T->H] {data!r}", flush=True)
                client_sock.sendall(data)
    finally:
        try:
            os.close(ser_fd)
        except OSError:
            pass


def main():
    parser = argparse.ArgumentParser(
        description="Bridge A64CoreMonitor EL2 USB CDC-ACM GDB port to local TCP for LLDB/GDB."
    )
    parser.add_argument(
        "--serial",
        "-s",
        default=None,
        help="Path to USB CDC-ACM GDB port (default: auto-detect /dev/cu.usbmodemA64C*)",
    )
    parser.add_argument(
        "--host",
        default="127.0.0.1",
        help="Local TCP bind address (default: 127.0.0.1)",
    )
    parser.add_argument(
        "--port",
        "-p",
        type=int,
        default=1234,
        help="Local TCP listen port (default: 1234)",
    )
    parser.add_argument(
        "--verbose",
        "-v",
        action="store_true",
        help="Dump raw RSP traffic between debugger and target",
    )
    args = parser.parse_args()

    srv = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
    srv.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
    srv.bind((args.host, args.port))
    srv.listen(1)

    gdb_port, log_port = auto_detect_ports()
    if args.serial:
        gdb_port = args.serial

    print(f"[bridge] Listening on {args.host}:{args.port}", flush=True)
    if gdb_port:
        print(f"[bridge] Target GDB serial : {gdb_port}", flush=True)
    else:
        print("[bridge] Waiting for A64Core USB CDC-ACM device to appear...", flush=True)
    if log_port:
        print(f"[bridge] Target Log serial : {log_port}  (view with: screen {log_port} 115200)", flush=True)
    print(f"[bridge] In LLDB, run: gdb-remote {args.host}:{args.port}", flush=True)

    try:
        while True:
            client, addr = srv.accept()
            print(f"[bridge] Accepted debugger connection from {addr[0]}:{addr[1]}", flush=True)
            try:
                ser_path = args.serial
                while not ser_path:
                    ser_path, _ = auto_detect_ports()
                    if not ser_path:
                        time.sleep(0.25)
                bridge_session(client, ser_path, verbose=args.verbose)
            except OSError as exc:
                print(f"[bridge] Session ended with OS error: {exc}", flush=True)
            finally:
                try:
                    client.close()
                except OSError:
                    pass
    except KeyboardInterrupt:
        print("\n[bridge] Stopped.", flush=True)
        return 0
    finally:
        srv.close()


if __name__ == "__main__":
    sys.exit(main())
