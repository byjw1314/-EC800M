from http.server import BaseHTTPRequestHandler, HTTPServer
from pathlib import Path
from urllib.error import HTTPError, URLError
from urllib.request import Request, urlopen


BACKEND = "http://124.223.24.193:8787"
ROOT = Path(__file__).resolve().parent
LOG = ROOT / "server.log"


def write_log(message):
    try:
        with LOG.open("a", encoding="utf-8") as f:
            f.write(message + "\n")
    except OSError:
        pass


class Handler(BaseHTTPRequestHandler):
    def do_GET(self):
        if self.path == "/" or self.path.startswith("/index.html"):
            self._send_file(ROOT / "index.html", "text/html; charset=utf-8")
            return
        if self.path.startswith("/api/"):
            self._proxy_get()
            return
        self.send_error(404)

    def _send_file(self, path, content_type):
        try:
            data = path.read_bytes()
        except OSError:
            self.send_error(404)
            return
        self.send_response(200)
        self.send_header("Content-Type", content_type)
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def _proxy_get(self):
        target = BACKEND + self.path
        try:
            req = Request(target, headers={"User-Agent": "local-frontend-proxy"})
            with urlopen(req, timeout=8) as resp:
                data = resp.read()
                content_type = resp.headers.get("Content-Type", "application/json")
                self.send_response(resp.status)
                self.send_header("Content-Type", content_type)
                self.send_header("Cache-Control", "no-store")
                self.send_header("Content-Length", str(len(data)))
                self.end_headers()
                self.wfile.write(data)
        except HTTPError as e:
            data = e.read()
            self.send_response(e.code)
            self.send_header("Content-Type", e.headers.get("Content-Type", "text/plain"))
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
        except URLError as e:
            data = ("backend unreachable: %r" % (e,)).encode("utf-8")
            self.send_response(502)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)

    def log_message(self, fmt, *args):
        write_log("%s - %s" % (self.address_string(), fmt % args))


if __name__ == "__main__":
    try:
        server = HTTPServer(("127.0.0.1", 8899), Handler)
        write_log("frontend ready: http://127.0.0.1:8899/")
        server.serve_forever()
    except Exception as e:
        write_log("frontend failed: %r" % (e,))
        raise
