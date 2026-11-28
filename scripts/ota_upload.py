#!/usr/bin/env python3
"""Upload the AIVIS firmware over Wi-Fi through a running Camera Lab (aivis-capturesys tools/camlab/camlab.py):
`pio run -e aivis_wifi -t upload`. The board needs AIVIS firmware >= 0.6.0 (two app slots) flashed once over USB.

Camera Lab checks the image (ESP32-P4, the AIVIS mark), sends it piece by piece; the board checks SHA-256 and the
image, restarts into it and keeps it when Camera Lab answers (otherwise it goes back to the old firmware by itself).
Env: AIVIS_CAMLAB (default http://127.0.0.1:8765), AIVIS_DEV (a Camera Lab device id; default: the board on Wi-Fi).
"""
import json
import os
import sys
import time
import urllib.error
import urllib.parse
import urllib.request

URL = os.environ.get("AIVIS_CAMLAB", "http://127.0.0.1:8765").rstrip("/")


def http(path, data=None):
    req = urllib.request.Request(URL + path, data=data,
                                 headers={"Content-Type": "application/octet-stream"} if data else {})
    with urllib.request.urlopen(req, timeout=60) as r:
        return json.loads(r.read() or b"{}")


def main():
    if len(sys.argv) < 2:
        sys.exit("usage: ota_upload.py firmware.bin")
    data = open(sys.argv[1], "rb").read()
    q = urllib.parse.urlencode({"dev": os.environ.get("AIVIS_DEV", "")})
    try:
        r = http(f"/api/ota?{q}", data)
    except (urllib.error.URLError, OSError) as exc:
        sys.exit(f"Camera Lab не отвечает на {URL} ({exc}): запусти его, плата должна быть в сети")
    if not r.get("ok"):
        sys.exit("✗ " + str(r.get("error")))
    print(f"→ {r.get('dev')}: {(r.get('image') or {}).get('fw')}, {len(data) / 1e6:.2f} МБ", flush=True)
    last = None
    while True:
        time.sleep(1)
        st = http("/api/ota")
        line = f"  {st.get('stage')} {st.get('pct')} % {st.get('msg') or ''}".rstrip()
        if line != last:
            print(line, flush=True)
            last = line
        if not st.get("running"):
            break
    if not st.get("ok"):
        sys.exit("✗ " + str(st.get("msg")))
    print("✓ " + str(st.get("msg")))


if __name__ == "__main__":
    main()
