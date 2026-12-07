"""
PID tuner local server.

    python tools/pid-tuner/server.py            -> open http://localhost:8000
    python tools/pid-tuner/server.py --port 8080 --serial COM5

Serves the tuner page, and when you press "Connect live" it runs `pros terminal`,
forwards the robot's PID log lines to the page, and saves every session to tools/pid-tuner/logs/.
Only the Python standard library is needed.
"""

import argparse
import datetime
import json
import os
import queue
import re
import shutil
import subprocess
import threading
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from urllib.parse import unquote

HERE = os.path.dirname(os.path.abspath(__file__))
PROJECT = os.path.abspath(os.path.join(HERE, "..", ".."))
LOGS = os.path.join(HERE, "logs")
os.makedirs(LOGS, exist_ok=True)


MAIN_CPP = os.path.join(PROJECT, "src", "main.cpp")


def find_autonomous(src):
    """Return (start, end) of `void autonomous() { ... }` in the source, or None. Skips strings and comments."""
    m = re.search(r"void\s+autonomous\s*\(\s*(void)?\s*\)\s*\{", src)
    if not m:
        return None
    i, depth, n = m.end(), 1, len(src)
    while i < n:
        c = src[i]
        if src.startswith("//", i):
            j = src.find("\n", i)
            i = n if j < 0 else j
            continue
        if src.startswith("/*", i):
            j = src.find("*/", i + 2)
            i = n if j < 0 else j + 2
            continue
        if c in "\"'":
            j = i + 1
            while j < n and src[j] != c:
                j += 2 if src[j] == "\\" else 1
            i = j + 1
            continue
        if c == "{":
            depth += 1
        elif c == "}":
            depth -= 1
            if depth == 0:
                return m.start(), i + 1
        i += 1
    return None


def read_autonomous():
    with open(MAIN_CPP, "r", encoding="utf-8", newline="") as f:
        src = f.read()
    span = find_autonomous(src)
    return {
        "path": os.path.relpath(MAIN_CPP, PROJECT).replace("\\", "/"),
        "mtime": os.path.getmtime(MAIN_CPP),
        "found": span is not None,
        "code": src[span[0]:span[1]] if span else "",
    }


class Live:
    """One `pros terminal` process shared by every open browser tab."""

    def __init__(self, serial_port):
        self.serial_port = serial_port
        self.proc = None
        self.clients = []
        self.lock = threading.Lock()
        self.log_path = None

    def broadcast(self, kind, data):
        with self.lock:
            for q in list(self.clients):
                q.put((kind, data))

    def start(self):
        with self.lock:
            if self.proc and self.proc.poll() is None:
                return
        pros = shutil.which("pros")
        if not pros:
            self.broadcast("status", "Could not find the 'pros' command. Is the PROS CLI installed / on PATH?")
            return
        cmd = [pros, "terminal", "--no-banner"]
        if self.serial_port:
            cmd.append(self.serial_port)
        stamp = datetime.datetime.now().strftime("%Y-%m-%d_%H-%M-%S")
        self.log_path = os.path.join(LOGS, f"session_{stamp}.log")
        env = dict(os.environ, PYTHONUNBUFFERED="1")
        self.proc = subprocess.Popen(cmd, cwd=PROJECT, stdout=subprocess.PIPE, stderr=subprocess.STDOUT,
                                     stdin=subprocess.DEVNULL, env=env, bufsize=0)
        self.broadcast("status", f"Running: {' '.join(cmd[1:])} (saving to logs/{os.path.basename(self.log_path)})")
        threading.Thread(target=self._read, args=(self.proc, self.log_path), daemon=True).start()

    def _read(self, proc, path):
        buf = b""
        with open(path, "w", encoding="utf-8") as log:
            while True:
                chunk = proc.stdout.read1(4096) if hasattr(proc.stdout, "read1") else proc.stdout.read(1)
                if not chunk:
                    break
                buf += chunk
                while b"\n" in buf:
                    raw, buf = buf.split(b"\n", 1)
                    line = raw.decode("utf-8", "replace").strip("\r")
                    at = line.find("@")
                    if at >= 0:  # robot PID line (strip anything the terminal put in front of it)
                        line = line[at:]
                        log.write(line + "\n")
                        log.flush()
                        self.broadcast("line", line)
                    elif line.strip():
                        self.broadcast("status", "terminal: " + line.strip()[:200])
        self.broadcast("status", f"pros terminal stopped (exit code {proc.wait()})")

    def stop(self):
        with self.lock:
            proc = self.proc
            self.proc = None
        if proc and proc.poll() is None:
            proc.terminate()


class Handler(SimpleHTTPRequestHandler):
    live: Live = None

    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=HERE, **kwargs)

    def log_message(self, *args):
        pass

    def _json(self, obj, code=200):
        body = json.dumps(obj).encode()
        self.send_response(code)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        if self.path == "/live/start":
            self.live.start()
            return self._json({"ok": True})
        if self.path == "/live/stop":
            self.live.stop()
            return self._json({"ok": True})
        self.send_error(404)

    def do_GET(self):
        if self.path == "/live":
            return self._stream()
        if self.path == "/auton":
            return self._json(read_autonomous())
        if self.path == "/auton/mtime":
            return self._json({"mtime": os.path.getmtime(MAIN_CPP)})
        if self.path == "/logs":
            files = sorted((f for f in os.listdir(LOGS) if f.endswith(".log")), reverse=True)
            return self._json(files)
        if self.path.startswith("/logs/"):
            name = os.path.basename(unquote(self.path[len("/logs/"):]))
            path = os.path.join(LOGS, name)
            if not os.path.isfile(path):
                return self.send_error(404)
            with open(path, "rb") as f:
                body = f.read()
            self.send_response(200)
            self.send_header("Content-Type", "text/plain; charset=utf-8")
            self.send_header("Content-Length", str(len(body)))
            self.end_headers()
            self.wfile.write(body)
            return
        return super().do_GET()

    def _stream(self):
        self.send_response(200)
        self.send_header("Content-Type", "text/event-stream")
        self.send_header("Cache-Control", "no-cache")
        self.end_headers()
        q = queue.Queue()
        with self.live.lock:
            self.live.clients.append(q)
        try:
            self.wfile.write(b": connected\n\n")
            self.wfile.flush()
            while True:
                try:
                    kind, data = q.get(timeout=15)
                    msg = f"event: {kind}\ndata: {data}\n\n"
                except queue.Empty:
                    msg = ": ping\n\n"
                self.wfile.write(msg.encode())
                self.wfile.flush()
        except (BrokenPipeError, ConnectionResetError, ConnectionAbortedError):
            pass
        finally:
            with self.live.lock:
                if q in self.live.clients:
                    self.live.clients.remove(q)


def main():
    ap = argparse.ArgumentParser(description="LemLib PID tuner")
    ap.add_argument("--port", type=int, default=8000, help="web page port (default 8000)")
    ap.add_argument("--serial", default=None, help="robot serial port, e.g. COM5 (default: let PROS pick)")
    args = ap.parse_args()
    Handler.live = Live(args.serial)
    server = ThreadingHTTPServer(("127.0.0.1", args.port), Handler)
    print(f"PID tuner running at http://localhost:{args.port}  (Ctrl+C to quit)")
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        pass
    finally:
        Handler.live.stop()


if __name__ == "__main__":
    main()
