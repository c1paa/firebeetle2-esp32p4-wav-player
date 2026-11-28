"""PlatformIO script (env aivis): Camera Lab of the AIVIS project, if it runs on this computer, owns the board's
USB port, so upload and the monitor would fail with "port busy". Before upload / monitor it stops the preview
stream and is paused for 30 minutes. Nothing happens when Camera Lab is not running (no effect elsewhere).
Give the port back to Camera Lab earlier:
    curl -X POST -H 'Content-Type: application/json' -d '{}' http://127.0.0.1:8765/api/resume
"""

import json
import time
import urllib.request

Import("env")  # noqa: F821 - provided by PlatformIO

HOST = "http://127.0.0.1:8765"


def call(path, body=None):
    try:
        data = json.dumps(body).encode() if body is not None else None
        req = urllib.request.Request(HOST + path, data=data, headers={"Content-Type": "application/json"},
                                     method="POST" if data is not None else "GET")
        return json.loads(urllib.request.urlopen(req, timeout=3).read() or b"{}")
    except (OSError, ValueError):
        return None


def pause_camlab(*_args, **_kwargs):
    for d in (call("/api/devices") or {}).get("devices", []):
        call("/api/cmd", {"dev": d.get("id", ""), "line": "stream off"})
    if call("/api/pause", {"seconds": 1800}) is not None:
        print("AIVIS: Camera Lab на паузе 30 мин, порт свободен")
        time.sleep(2.5)


for target in ("upload", "monitor"):
    env.AddPreAction(target, pause_camlab)  # noqa: F821
