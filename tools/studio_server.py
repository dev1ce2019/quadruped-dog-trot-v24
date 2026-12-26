#!/usr/bin/env python3
"""Zero-dependency local HTTP bridge for V24_步态调试上位机.html.

Serves the workspace over http://127.0.0.1:8765 so Chrome/Edge unlock
the Web Serial API, and provides GET /api/project-status and
GET /api/keil-log?offset=<bytes> for live Keil dog_debug.log tailing.
"""
from __future__ import annotations

import json
import mimetypes
import sys
import urllib.request
import webbrowser
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, unquote, urlparse

ROOT = Path(__file__).resolve().parent.parent
PORT = 8765
HOST = "127.0.0.1"
DEFAULT_PAGE = "V24_步态调试上位机.html"
LOG_CANDIDATES = [
    ROOT / "dog_debug.log",
    ROOT / "CoursePS2_TrotV24" / "DogPS2" / "CoursePS2" / "USER" / "dog_debug.log",
    ROOT / "CoursePS2_TrotV24" / "DogPS2" / "CoursePS2" / "dog_debug.log",
    ROOT / "CoursePS2_TrotV24" / "DogPS2" / "dog_debug.log",
]


def find_keil_log(custom: str | None = None) -> Path | None:
    if custom:
        candidate = (ROOT / custom).resolve()
        try:
            candidate.relative_to(ROOT)
        except ValueError:
            return None
        return candidate if candidate.is_file() else None
    existing = [p for p in LOG_CANDIDATES if p.is_file()]
    if not existing:
        return None
    existing.sort(key=lambda p: p.stat().st_mtime, reverse=True)
    return existing[0]


class Handler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(ROOT), **kwargs)

    def log_message(self, fmt: str, *args):
        # Keep console quiet for 200ms polling calls
        if args and "/api/keil-log" in str(args[0]):
            return
        super().log_message(fmt, *args)

    def send_json(self, code: int, payload: dict):
        data = json.dumps(payload, ensure_ascii=False).encode("utf-8")
        self.send_response(code)
        self.send_header("Content-Type", "application/json; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(data)))
        self.end_headers()
        self.wfile.write(data)

    def do_GET(self):
        parsed = urlparse(self.path)
        path = unquote(parsed.path)

        if path == "/api/project-status":
            log_path = find_keil_log()
            self.send_json(200, {
                "ok": True,
                "root": str(ROOT),
                "defaultPage": DEFAULT_PAGE,
                "keilLogExists": log_path is not None,
                "keilLogPath": str(log_path.relative_to(ROOT)) if log_path else None,
                "keilLogSize": log_path.stat().st_size if log_path else 0,
            })
            return

        if path == "/api/keil-log":
            qs = parse_qs(parsed.query)
            custom = qs.get("path", [None])[0]
            try:
                offset = max(0, int(qs.get("offset", ["0"])[0]))
            except ValueError:
                offset = 0
            log_path = find_keil_log(custom)
            if not log_path:
                self.send_json(200, {"exists": False, "path": None, "offset": 0, "reset": False, "content": ""})
                return
            size = log_path.stat().st_size
            reset = False
            if offset > size:
                offset = 0
                reset = True
            content = ""
            if size > offset:
                with log_path.open("rb") as f:
                    f.seek(offset)
                    chunk = f.read(min(size - offset, 256 * 1024))
                    offset += len(chunk)
                    content = chunk.decode("utf-8", errors="replace")
            self.send_json(200, {
                "exists": True,
                "path": str(log_path.relative_to(ROOT)).replace("\\", "/"),
                "size": size,
                "offset": offset,
                "reset": reset,
                "content": content,
            })
            return

        rel = DEFAULT_PAGE if path in ("", "/") else path.lstrip("/")
        target = (ROOT / rel).resolve()
        try:
            target.relative_to(ROOT)
        except ValueError:
            self.send_error(403, "Forbidden")
            return
        if target.is_file() and target.suffix.lower() in (".html", ".js", ".py", ".css", ".txt", ".md", ".log"):
            ctype = mimetypes.guess_type(str(target))[0] or "text/plain"
            data = target.read_bytes()
            self.send_response(200)
            self.send_header("Content-Type", f"{ctype}; charset=utf-8")
            self.send_header("Cache-Control", "no-store")
            self.send_header("Content-Length", str(len(data)))
            self.end_headers()
            self.wfile.write(data)
            return

        if path in ("", "/"):
            self.path = "/" + DEFAULT_PAGE
        else:
            self.path = "/" + rel
        super().do_GET()


class ReusableThreadingHTTPServer(ThreadingHTTPServer):
    allow_reuse_address = True


def _is_already_running(url: str) -> bool:
    try:
        with urllib.request.urlopen(url + "api/project-status", timeout=1.5) as resp:
            return resp.status == 200
    except Exception:
        return False


def main():
    no_open = "--no-open" in sys.argv
    port = PORT
    for arg in sys.argv[1:]:
        if arg.isdigit():
            port = int(arg)
    url = f"http://{HOST}:{port}/"
    try:
        server = ReusableThreadingHTTPServer((HOST, port), Handler)
    except OSError as exc:
        if _is_already_running(url):
            print(f"[V24 Studio] 本地服务已在运行: {url}")
            if not no_open:
                try:
                    webbrowser.open(url)
                except Exception:
                    pass
            return
        print(f"[V24 Studio] 端口 {port} 绑定失败: {exc}", file=sys.stderr)
        sys.exit(1)
    print(f"[V24 Studio] 本地服务已启动: {url}")
    print(f"[V24 Studio] 工作区根目录: {ROOT}")
    print("[V24 Studio] 按 Ctrl+C 退出服务。")
    if not no_open:
        try:
            webbrowser.open(url)
        except Exception:
            pass
    try:
        server.serve_forever()
    except KeyboardInterrupt:
        print("\n[V24 Studio] 服务已停止。")
    finally:
        server.server_close()


if __name__ == "__main__":
    main()
