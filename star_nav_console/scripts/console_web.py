"""The console for browsers: the page's files and gRPC-Web (no ROS).

A browser cannot open a gRPC connection, so the page speaks gRPC-Web: each
call is an HTTP POST to /<service>/<method> whose body is the request in a
frame, and the reply is the answer's frames followed by one with the status.
This server passes the calls to the gRPC server next to it and frames what
comes back, the job a proxy like Envoy does in a larger system.

A frame is one byte of flags (0x80: the status, else a message), four bytes
of length and the bytes. Only the binary form (application/grpc-web+proto)
is served, not the base64 one (grpc-web-text).

Nothing here asks who is calling: whoever reaches the port can drive the
robot. It listens on this computer only unless told otherwise.
"""

import json
import os
import struct
import threading
import urllib.parse
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import grpc

FILE_TYPES = {
    ".html": "text/html; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".mjs": "text/javascript; charset=utf-8",
    ".svg": "image/svg+xml",
    ".png": "image/png",
}
GRPC_WEB = "application/grpc-web+proto"
MAX_REQUEST = 1 << 20  # bytes


def frame(payload, status=False):
    return struct.pack(">BI", 0x80 if status else 0, len(payload)) + payload


def unframe(body):
    """The message of a request's body (one frame)."""
    if len(body) < 5:
        raise ValueError("no frame")
    flags, length = struct.unpack(">BI", body[:5])
    if flags != 0 or len(body) != 5 + length:
        raise ValueError("not one message frame")
    return body[5:]


def status_frame(code=0, message=""):
    text = "grpc-status: %d\r\ngrpc-message: %s\r\n" % (code, urllib.parse.quote(message))
    return frame(text.encode("ascii"), status=True)


class _Handler(BaseHTTPRequestHandler):
    protocol_version = "HTTP/1.1"
    timeout = 60.0  # an idle connection is closed

    def log_message(self, fmt, *args):
        pass

    def _send(self, code, content_type, body):
        self.send_response(code)
        self.send_header("Content-Type", content_type)
        self.send_header("Content-Length", str(len(body)))
        self.send_header("Cache-Control", "no-cache")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.send_header("Content-Security-Policy", "default-src 'self'")
        self.end_headers()
        self.wfile.write(body)

    def do_GET(self):
        path = urllib.parse.urlparse(self.path).path
        if path == "/schema.json":
            self._send(200, "application/json", self.server.schema)
            return
        name = "index.html" if path == "/" else path.lstrip("/")
        content_type = FILE_TYPES.get(os.path.splitext(name)[1])
        # The page's files are in one directory: no path in a name
        if content_type is None or os.path.basename(name) != name:
            self.send_error(404)
            return
        try:
            with open(os.path.join(self.server.root, name), "rb") as f:
                body = f.read()
        except OSError:
            self.send_error(404)
            return
        self._send(200, content_type, body)

    def do_POST(self):
        # A page of another site must not reach the robot through the
        # operator's browser. Its request names its own origin, and a
        # request that could do without (a form's) has another content type.
        origin = self.headers.get("Origin")
        if origin and urllib.parse.urlparse(origin).netloc != self.headers.get("Host"):
            self.send_error(403, "another site's page")
            return
        content_type = self.headers.get("Content-Type", "")
        if content_type not in ("application/grpc-web", GRPC_WEB):
            self.send_error(415, "gRPC-Web in binary only")
            return
        service, _, method = self.path.strip("/").partition("/")
        if service != self.server.service or method not in self.server.methods:
            self.send_error(404)
            return
        try:
            length = int(self.headers.get("Content-Length", ""))
            if not 0 <= length <= MAX_REQUEST:
                raise ValueError("too long")
            request = unframe(self.rfile.read(length))
        except ValueError:
            self.send_error(400)
            return
        if self.server.methods[method]:
            self._stream(method, request)
        else:
            self._unary(method, request)

    def _call(self, method):
        return "/%s/%s" % (self.server.service, method)

    def _unary(self, method, request):
        try:
            reply = self.server.channel.unary_unary(self._call(method))(request, timeout=10.0)
            body = frame(reply) + status_frame()
        except grpc.RpcError as e:
            body = status_frame(e.code().value[0], e.details() or "")
        self._send(200, GRPC_WEB, body)

    def _stream(self, method, request):
        call = self.server.channel.unary_stream(self._call(method))(request)
        self.send_response(200)
        self.send_header("Content-Type", GRPC_WEB)
        self.send_header("Transfer-Encoding", "chunked")
        self.send_header("Cache-Control", "no-cache")
        self.send_header("X-Content-Type-Options", "nosniff")
        self.end_headers()
        try:
            try:
                for reply in call:
                    self._chunk(frame(reply))
                self._chunk(status_frame())
            except grpc.RpcError as e:
                self._chunk(status_frame(e.code().value[0], e.details() or ""))
            self.wfile.write(b"0\r\n\r\n")
        except OSError:
            # The page went away
            self.close_connection = True
        finally:
            call.cancel()

    def _chunk(self, data):
        self.wfile.write(b"%x\r\n%s\r\n" % (len(data), data))
        self.wfile.flush()


class _Server(ThreadingHTTPServer):
    daemon_threads = True
    allow_reuse_address = True


def serve(root, schema, grpc_address, host="127.0.0.1", port=8090):
    """Starts the web server in a thread; returns it (``server_port``,
    ``shutdown()``). ``schema`` is console_rpc.schema's dict."""
    server = _Server((host, port), _Handler)
    server.root = root
    server.schema = json.dumps(schema).encode("utf-8")
    server.service = schema["service"]
    server.methods = {name: m["stream"] for name, m in schema["methods"].items()}
    server.channel = grpc.insecure_channel(grpc_address)
    thread = threading.Thread(target=server.serve_forever, name="console_web")
    thread.daemon = True
    thread.start()
    return server
