"""pyserial-style port over raw TCP, for the ESP32 WiFi transport.

The firmware's WiFiTransport carries the exact byte stream USB does on TCP port
5000, so the driver only needs a stream with the few pyserial members it uses:
in_waiting, read(), write(), flush(), close(), is_open.

Why not pyserial's socket:// handler: its in_waiting reports 0 or 1 (whether
the socket is readable), not a byte count. Eris reads read(in_waiting), so it
crawled along one byte per call and DESC timed out.
"""
import select
import socket
import time

DEFAULT_PORT = 5000


def parse_address(port, default_port=DEFAULT_PORT):
    """'host' / 'host:port' / 'socket://host:port' / '[v6]' / '[v6]:port' -> (host, port)."""
    if port.startswith('socket://'):
        port = port[len('socket://'):]
    if port.startswith('['):                  # bracketed IPv6, optionally with a port
        host, _, rest = port[1:].partition(']')
        return host, int(rest[1:]) if rest.startswith(':') else default_port
    if port.count(':') == 1:                  # host:port (bare IPv6 literals have more colons)
        host, p = port.split(':')
        return host, int(p)
    return port, default_port


class TCPPort:
    def __init__(self, port, timeout=1.0, connect_timeout=5.0, token=None):
        self.host, self.port = parse_address(port)
        self.timeout = timeout
        self._buf = bytearray()
        self._sock = socket.create_connection((self.host, self.port), timeout=connect_timeout)
        self._sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        self._sock.setblocking(False)
        if token:
            # Boards using SerialCom::setWiFiToken() ignore the connection until
            # this line arrives, and drop it on a wrong token.
            self.write(('AUTH %s\n' % token).encode())
            # A wrong token gets the connection closed right away; say so here
            # rather than failing on the first command with a socket error.
            self._pump(0.3)
            if self._sock is None:
                raise ConnectionError('%s:%d closed the connection after AUTH: wrong token?'
                                      % (self.host, self.port))

    def _pump(self, wait=0.0):
        """Move whatever the socket holds into the buffer."""
        if self._sock is None:
            return
        r, _, _ = select.select([self._sock], [], [], wait)
        while r:
            try:
                chunk = self._sock.recv(65536)
            except BlockingIOError:
                break
            if not chunk:                     # peer closed
                self.close()
                break
            self._buf += chunk
            r, _, _ = select.select([self._sock], [], [], 0)

    @property
    def in_waiting(self):
        self._pump()
        return len(self._buf)

    @property
    def is_open(self):
        return self._sock is not None

    def _require_open(self):
        if self._sock is None:
            raise ConnectionError('WiFi link to %s:%d is closed' % (self.host, self.port))

    def read(self, size=1):
        """pyserial semantics: wait until `size` bytes arrive or `timeout` passes,
        then return what there is. Buffered bytes are still returned after the
        board hangs up."""
        deadline = time.monotonic() + (self.timeout or 0)
        self._pump()
        while len(self._buf) < size and self._sock is not None:
            left = deadline - time.monotonic()
            if left <= 0:
                break
            self._pump(left)
        out = bytes(self._buf[:size])
        del self._buf[:size]
        return out

    def write(self, data):
        self._require_open()
        self._sock.setblocking(True)
        try:
            self._sock.sendall(data)
        except OSError as ex:
            self.close()
            raise ConnectionError('WiFi link to %s:%d lost: %s' % (self.host, self.port, ex)) from ex
        finally:
            if self._sock is not None:
                self._sock.setblocking(False)
        return len(data)

    def flush(self):
        pass

    def close(self):
        if self._sock is not None:
            try:
                self._sock.close()
            finally:
                self._sock = None
