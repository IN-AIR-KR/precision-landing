#!/usr/bin/env python3
"""Tunnel Gazebo's two UDP multicast discovery channels over localhost TCP.

Docker Desktop host networking forwards TCP/UDP unicast, not multicast.
Only discovery packets pass here; Gazebo's advertised TCP endpoints carry data.
Run server on macOS and client in the host-networked Linux container.
"""
import argparse
import os
import selectors
import socket
import struct
import time


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('mode', choices=['server', 'client'])
    parser.add_argument('--host', default='127.0.0.1')
    parser.add_argument('--port', type=int, default=19999)
    args = parser.parse_args()
    group = os.environ.get('GZ_DISCOVERY_MULTICAST_IP', '239.255.0.7')
    interface = os.environ.get('GZ_IP', '127.0.0.1')
    ports = [int(os.environ.get('GZ_DISCOVERY_MSG_PORT', 10317)),
             int(os.environ.get('GZ_DISCOVERY_SRV_PORT', 10318))]
    wire_to_local = dict(zip((10317, 10318), ports))
    local_to_wire = dict(zip(ports, (10317, 10318)))
    selector = selectors.DefaultSelector()
    sockets = []
    injectors = {}
    connection = None
    buffer = bytearray()
    forwarded = received = 0
    try:
        for port in ports:
            receiver = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sockets.append(receiver)
            receiver.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            if hasattr(socket, 'SO_REUSEPORT'):
                receiver.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEPORT, 1)
            receiver.bind(('', port))
            receiver.setsockopt(socket.IPPROTO_IP, socket.IP_ADD_MEMBERSHIP,
                               socket.inet_aton(group) + socket.inet_aton(interface))
            selector.register(receiver, selectors.EVENT_READ, port)
            injector = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            sockets.append(injector)
            injector.bind((interface, 0))
            injector.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_IF,
                               socket.inet_aton(interface))
            injector.setsockopt(socket.IPPROTO_IP, socket.IP_MULTICAST_TTL, 1)
            injectors[port] = injector
        if args.mode == 'server':
            listener = socket.socket()
            sockets.append(listener)
            listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            listener.bind((args.host, args.port))
            listener.listen(1)
            selector.register(listener, selectors.EVENT_READ, 'accept')
            print(f'Discovery tunnel listening on {args.host}:{args.port}', flush=True)
        else:
            for attempt in range(30):
                try:
                    connection = socket.create_connection((args.host, args.port), timeout=2)
                    break
                except OSError:
                    if attempt == 29:
                        raise
                    time.sleep(1)
            connection.settimeout(5)
            selector.register(connection, selectors.EVENT_READ, 'tcp')
            print('Discovery tunnel connected', flush=True)
        while True:
            for key, _ in selector.select():
                if key.data == 'accept':
                    new_connection, _ = key.fileobj.accept()
                    if connection is not None:
                        selector.unregister(connection)
                        connection.close()
                    connection = new_connection
                    connection.settimeout(5)
                    buffer.clear()
                    selector.register(connection, selectors.EVENT_READ, 'tcp')
                    print('Discovery tunnel client accepted', flush=True)
                elif key.data == 'tcp':
                    try:
                        chunk = connection.recv(65536)
                    except OSError:
                        chunk = b''
                    if not chunk:
                        selector.unregister(connection)
                        connection.close()
                        connection = None
                        buffer.clear()
                        if args.mode == 'client':
                            return
                        print('Discovery tunnel client disconnected', flush=True)
                        continue
                    buffer.extend(chunk)
                    while len(buffer) >= 6:
                        port, size = struct.unpack('!HI', buffer[:6])
                        if port not in wire_to_local or not 0 < size <= 65535:
                            raise ValueError('Invalid discovery tunnel frame')
                        if len(buffer) < size + 6:
                            break
                        local_port = wire_to_local[port]
                        injectors[local_port].sendto(buffer[6:6 + size], (group, local_port))
                        received += 1
                        if received <= 2:
                            print(f'TCP -> UDP {port}: {size} bytes', flush=True)
                        del buffer[:6 + size]
                else:
                    port = key.data
                    packet, address = key.fileobj.recvfrom(65535)
                    # Ignore our injected multicast, preventing tunnel feedback.
                    if address[1] == injectors[port].getsockname()[1]:
                        continue
                    if connection is not None:
                        try:
                            connection.sendall(struct.pack('!HI', local_to_wire[port], len(packet)) + packet)
                        except OSError:
                            selector.unregister(connection)
                            connection.close()
                            connection = None
                            buffer.clear()
                            if args.mode == 'client':
                                return
                            continue
                        forwarded += 1
                        if forwarded <= 2:
                            print(f'UDP {port} -> TCP: {len(packet)} bytes from {address}', flush=True)
    finally:
        if connection is not None:
            connection.close()
        selector.close()
        for sock in sockets:
            sock.close()


if __name__ == '__main__':
    try:
        main()
    except KeyboardInterrupt:
        pass
