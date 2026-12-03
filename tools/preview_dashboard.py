#!/usr/bin/env python3
"""Serve the robot dashboard on this computer, with fake live readings.

No ESP32 is required. From the repo root, in one terminal:

    python3 tools/preview_dashboard.py

Then open http://127.0.0.1:8080

The preview opens inside a phone-sized frame so the page matches a phone.

Applying a PID value on that page writes the same number into the
straight-drive source (lib/pidstraight/pidstraight.cpp and
pidstraighttof.cpp) and into the dashboard input default.

From a second terminal, push lines the page will draw:

    python3 tools/preview_dashboard.py send 'GRAPH_NODE,4,2,2'
    python3 tools/preview_dashboard.py send 'GRAPH_EDGE,0,4,1.00'
    python3 tools/preview_dashboard.py console
"""

import math
import re
import sys
import threading
import time
import urllib.error
import urllib.parse
import urllib.request
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import parse_qs, urlparse

REPO = Path(__file__).resolve().parents[1]
ROOT = REPO / "lib" / "portal" / "web"
PORT = 8080
PHONE_WIDTH = 390
PHONE_HEIGHT = 844

PHONE_FRAME = f"""<!DOCTYPE html>
<html lang="en">
<head>
    <meta charset="UTF-8">
    <meta name="viewport" content="width=device-width, initial-scale=1">
    <title>Micromouse Dashboard Preview</title>
    <style>
        * {{ box-sizing: border-box; }}
        body {{
            margin: 0;
            min-height: 100vh;
            display: grid;
            place-items: center;
            background: #020617;
            color: #94a3b8;
            font-family: system-ui, sans-serif;
        }}
        .phone {{
            width: min({PHONE_WIDTH}px, calc(100vw - 32px));
            height: min({PHONE_HEIGHT}px, calc(100vh - 32px));
            padding: 14px 12px 18px;
            background: #0f172a;
            border: 3px solid #334155;
            border-radius: 36px;
            box-shadow: 0 24px 70px rgba(0, 0, 0, 0.45);
        }}
        iframe {{
            display: block;
            width: 100%;
            height: 100%;
            border: 0;
            border-radius: 24px;
            background: #111827;
        }}
        @media (max-width: 480px) {{
            body {{ display: block; background: #111827; }}
            .phone {{
                width: 100vw;
                height: 100vh;
                padding: 0;
                border: 0;
                border-radius: 0;
                box-shadow: none;
            }}
            iframe {{ border-radius: 0; }}
        }}
    </style>
</head>
<body>
    <div class="phone">
        <iframe src="/dashboard" title="Phone screen"></iframe>
    </div>
</body>
</html>
"""

# Same ranges as setPidParameter() in lib/pidstraight/pidstraight.cpp.
PID_LIMITS = {
    "Kp_dist": (0, 15),
    "Ki_dist": (0, 5),
    "Kd_dist": (0, 5),
    "Kp_angle": (0, 10),
    "Ki_angle": (0, 5),
    "Kd_angle": (0, 5),
    "Kp_lat": (0, 10),
    "Kd_lat": (0, 5),
    "Kp_wall": (0, 10),
    "Kd_wall": (0, 5),
    "max_speed": (0, 255),
}

PID_INPUTS = {
    "Kp_dist": "kp-dist",
    "Ki_dist": "ki-dist",
    "Kd_dist": "kd-dist",
    "Kp_angle": "kp-angle",
    "Ki_angle": "ki-angle",
    "Kd_angle": "kd-angle",
    "Kp_lat": "kp-lat",
    "Kd_lat": "kd-lat",
    "Kp_wall": "kp-wall",
    "Kd_wall": "kd-wall",
}

PID_SOURCES = [
    REPO / "lib" / "pidstraight" / "pidstraight.cpp",
    REPO / "lib" / "pidstraight" / "pidstraighttof.cpp",
]

TYPES = {
    ".html": "text/html; charset=utf-8",
    ".css": "text/css; charset=utf-8",
    ".js": "application/javascript; charset=utf-8",
}

LINES = [
    "GRAPH_RESET",
    "GRAPH_NODE,0,0,0",
    "GRAPH_NODE,1,1,0",
    "GRAPH_NODE,2,1,1",
    "GRAPH_NODE,3,0,1",
    "GRAPH_EDGE,0,1,1.00",
    "GRAPH_EDGE,1,0,1.00",
    "GRAPH_EDGE,1,2,1.00",
    "GRAPH_EDGE,2,1,1.00",
    "GRAPH_EDGE,2,3,1.00",
    "GRAPH_EDGE,3,2,1.00",
    "BOOT OK",
    "IMU SETUP DONE",
    "MOTOR SETUP DONE",
    "Preview mode: this data is not from the robot",
]
NEXT_ID = len(LINES) + 1
LAST_LOG = 0.0
LOCK = threading.Lock()

CONSOLE_HELP = """\
Type a dashboard line and press Enter. quit leaves this prompt.

  GRAPH_RESET
  GRAPH_NODE,<id>,<x>,<y>
  GRAPH_EDGE,<from>,<to>,<cost>
  BOT_STATE,<x>,<y>,<yaw>,<heading 0-3>,<node>
  Left|<mm>    Front|<mm>    Right|<mm>
  any other text is a serial log line
"""


def format_gain(old, value):
    if "." not in old and abs(value - round(value)) < 1e-9:
        return str(int(round(value)))
    text = f"{value:.6f}".rstrip("0").rstrip(".")
    if "." not in text:
        text += ".0"
    return text


def replace_pid_initializer(source, name, value):
    pattern = re.compile(
        rf"^(\s*double\s+{re.escape(name)}\s*=\s*)(-?\d+(?:\.\d+)?)(\s*;)",
        re.MULTILINE,
    )
    match = pattern.search(source)
    if match is None:
        return source, False
    formatted = format_gain(match.group(2), value)
    updated = pattern.sub(rf"\g<1>{formatted}\g<3>", source, count=1)
    return updated, updated != source


def embed_portal_html():
    data = (ROOT / "index.html").read_bytes()
    rows = []
    for start in range(0, len(data), 16):
        chunk = data[start:start + 16]
        rows.append("  " + ", ".join(f"0x{byte:02x}" for byte in chunk) + ",")
    text = (
        "// Generated from lib/portal/web/index.html. Do not edit.\n"
        "#pragma once\n"
        "#include <pgmspace.h>\n"
        "const unsigned char index_html[] PROGMEM = {\n"
        + "\n".join(rows)
        + "\n};\n"
        + f"const unsigned int index_html_len = {len(data)};\n"
    )
    (REPO / "lib" / "portal" / "index_html.h").write_text(text)


def persist_pid(name, value):
    """Write a website PID change into the firmware source."""
    limits = PID_LIMITS.get(name)
    if limits is None or not (limits[0] <= value <= limits[1]):
        return False

    wrote = False
    changed_any = False
    for path in PID_SOURCES:
        source = path.read_text()
        updated, changed = replace_pid_initializer(source, name, value)
        if changed:
            path.write_text(updated)
            wrote = True
            changed_any = True
        elif re.search(
            rf"^\s*double\s+{re.escape(name)}\s*=\s*-?\d+(?:\.\d+)?\s*;",
            source,
            re.MULTILINE,
        ):
            wrote = True

    input_id = PID_INPUTS.get(name)
    if input_id is not None:
        html_path = ROOT / "index.html"
        html = html_path.read_text()
        pattern = re.compile(
            rf'(id="{re.escape(input_id)}"[^>]*\bvalue=")([^"]*)(")'
        )
        match = pattern.search(html)
        if match is not None:
            formatted = format_gain(match.group(2), value)
            updated = pattern.sub(rf"\g<1>{formatted}\g<3>", html, count=1)
            if updated != html:
                html_path.write_text(updated)
                embed_portal_html()
                changed_any = True
            wrote = True

    if changed_any:
        print(f"Saved {name} = {value:g} into the PID source")
    return wrote


def push_line(text):
    global NEXT_ID
    with LOCK:
        LINES.append(text)
        NEXT_ID += 1


def live_lines():
    global NEXT_ID, LAST_LOG
    now = time.time()
    if now - LAST_LOG >= 2:
        LAST_LOG = now
        # LINES.append(f"Preview log {time.strftime('%H:%M:%S')}")
        NEXT_ID += 1
    return NEXT_ID - 1


class PreviewHandler(BaseHTTPRequestHandler):
    def do_GET(self):
        path = urlparse(self.path).path
        if path == "/lines":
            self.send_lines()
            return
        if path == "/":
            self.send_phone_frame()
            return
        if path == "/dashboard":
            path = "/index.html"
        file_path = (ROOT / path.lstrip("/")).resolve()
        if not str(file_path).startswith(str(ROOT.resolve())) or not file_path.is_file():
            self.send_error(404)
            return
        body = file_path.read_bytes()
        self.send_response(200)
        self.send_header("Content-Type", TYPES.get(file_path.suffix, "text/plain"))
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def send_phone_frame(self):
        body = PHONE_FRAME.encode()
        self.send_response(200)
        self.send_header("Content-Type", "text/html; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def do_POST(self):
        path = urlparse(self.path).path
        if path not in ("/command", "/inject"):
            self.send_error(404)
            return
        length = int(self.headers.get("Content-Length", "0"))
        raw = self.rfile.read(length).decode("utf-8", "replace")
        fields = parse_qs(raw)
        command = fields.get("line", [""])[0].strip()
        if path == "/inject":
            if not command:
                body, status = b"empty", 400
            else:
                push_line(command)
                body, status = b"queued", 200
        else:
            parts = command.split(",")
            try:
                value = float(parts[2]) if len(parts) == 3 else None
            except ValueError:
                value = None
            if (
                len(parts) == 3
                and parts[0] == "SET"
                and value is not None
                and persist_pid(parts[1], value)
            ):
                push_line(f"ACK,{parts[1]},{value:.2f}")
                body, status = b"queued", 200
            else:
                body, status = b"rejected", 400
        self.send_response(status)
        self.send_header("Content-Type", "text/plain")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def send_lines(self):
        query = parse_qs(urlparse(self.path).query)
        after = int(query.get("after", ["0"])[0] or 0)
        with LOCK:
            seq = live_lines()
            snapshot = list(LINES)
        now = time.time()
        left = 160 + int(25 * math.sin(now))
        front = 220 + int(40 * math.sin(now / 1.7))
        right = 150 + int(20 * math.cos(now / 1.3))
        yaw = 20 * math.sin(now / 2)
        rows = [f"#{seq}"]
        if after == 0:
            rows.extend(snapshot)
        else:
            # Ids are 1-based positions in LINES.
            for index, text in enumerate(snapshot, start=1):
                if index > after:
                    rows.append(text)
        rows.append(f"Left|{left}")
        rows.append(f"Front|{front}")
        rows.append(f"Right|{right}")
        rows.append(f"BOT_STATE,1,2,{yaw:.1f},1,2")
        body = ("\n".join(rows) + "\n").encode()
        self.send_response(200)
        self.send_header("Content-Type", "text/plain; charset=utf-8")
        self.send_header("Cache-Control", "no-store")
        self.send_header("Content-Length", str(len(body)))
        self.end_headers()
        self.wfile.write(body)

    def log_message(self, fmt, *args):
        return


def post_line(line):
    data = urllib.parse.urlencode({"line": line}).encode()
    request = urllib.request.Request(
        f"http://127.0.0.1:{PORT}/inject", data=data, method="POST"
    )
    try:
        with urllib.request.urlopen(request, timeout=2) as response:
            return response.read().decode().strip()
    except urllib.error.URLError:
        print(
            "Preview server is not running. Start it first with:\n"
            "  python3 tools/preview_dashboard.py",
            file=sys.stderr,
        )
        sys.exit(1)


def send_lines(lines):
    if not lines:
        print("Give at least one line, for example:", file=sys.stderr)
        print("  python3 tools/preview_dashboard.py send 'GRAPH_NODE,4,2,2'", file=sys.stderr)
        sys.exit(1)
    for line in lines:
        print(f"{post_line(line)}: {line}")


def console():
    print(CONSOLE_HELP)
    while True:
        try:
            line = input("preview> ").strip()
        except (EOFError, KeyboardInterrupt):
            print()
            return
        if line in ("quit", "exit"):
            return
        if not line:
            continue
        print(post_line(line))


def serve():
    server = ThreadingHTTPServer(("127.0.0.1", PORT), PreviewHandler)
    # print(f"Dashboard preview: http://127.0.0.1:{PORT}")
    print("From another terminal:")
    print("  python3 tools/preview_dashboard.py send 'GRAPH_NODE,4,2,2'")
    print("  python3 tools/preview_dashboard.py console")
    server.serve_forever()


if __name__ == "__main__":
    command = sys.argv[1] if len(sys.argv) > 1 else "serve"
    if command == "serve":
        serve()
    elif command == "send":
        send_lines(sys.argv[2:])
    elif command == "console":
        console()
    else:
        print(f"Unknown command: {command}", file=sys.stderr)
        print("Use serve, send, or console.", file=sys.stderr)
        sys.exit(1)
