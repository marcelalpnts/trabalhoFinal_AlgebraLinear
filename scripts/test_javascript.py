"""Executa a suíte JavaScript no Chrome/Chromium headless, sem dependências Python externas."""
from __future__ import annotations

import os
import shlex
import shutil
import sys
import tempfile
import threading
from http.server import SimpleHTTPRequestHandler, ThreadingHTTPServer
from pathlib import Path
from urllib.parse import quote
import subprocess

ROOT = Path(__file__).resolve().parents[1]

class QuietHandler(SimpleHTTPRequestHandler):
    def __init__(self, *args, **kwargs):
        super().__init__(*args, directory=str(ROOT), **kwargs)

    def log_message(self, *_args):
        pass


def main() -> int:
    configured = os.environ.get("BROWSER", "").strip()
    candidates = shlex.split(configured) if configured else ["google-chrome", "chromium", "chromium-browser", "chrome"]
    browser = next((shutil.which(candidate) for candidate in candidates if shutil.which(candidate)), None)
    if browser is None:
        print("SKIP: nenhum Chrome/Chromium encontrado; suíte JavaScript não executada.")
        return 0

    server = ThreadingHTTPServer(("127.0.0.1", 0), QuietHandler)
    thread = threading.Thread(target=server.serve_forever, daemon=True)
    thread.start()
    base_url = f"http://127.0.0.1:{server.server_address[1]}"
    try:
        checks = [
            ("/tests/web/kinematics.html", "JS_TESTS_PASSED:"),
            ("/tests/web/presentation-smoke.html", "PRESENTATION_TESTS_PASSED:"),
        ]
        for page, marker in checks:
            with tempfile.TemporaryDirectory(prefix="algebra-linear-chrome-") as profile:
                command = [
                    browser,
                    "--headless",
                    "--disable-dev-shm-usage",
                    "--disable-background-networking",
                    "--enable-webgl",
                    "--use-gl=angle",
                    "--use-angle=swiftshader",
                    "--no-first-run",
                    f"--user-data-dir={profile}",
                    "--window-size=1280,900",
                    "--virtual-time-budget=20000",
                    "--dump-dom",
                    base_url + page,
                ]
                result = subprocess.run(command, text=True, capture_output=True, timeout=60)
            output = result.stdout
            if result.returncode != 0:
                print(f"ERRO: Chrome/Chromium encerrou com erro ao abrir {page}.")
                print(result.stderr[-3000:])
                return result.returncode or 1
            if marker not in output:
                print(f"ERRO: a página {page} não publicou o marcador de sucesso.")
                print(output[-3000:])
                print(result.stderr[-3000:])
                return 1
            line = next(line for line in output.splitlines() if marker in line)
            count = int(line.split(marker, 1)[1].split("<", 1)[0])
            label = "motor JavaScript" if page.endswith("kinematics.html") else "apresentação interativa"
            print(f"{label}: {count} grupos aprovados no Chrome headless.")
        return 0
    except subprocess.TimeoutExpired:
        print("ERRO: Chrome/Chromium excedeu 60 segundos.")
        return 1
    finally:
        server.shutdown()
        server.server_close()
        thread.join(timeout=2)

if __name__ == "__main__":
    raise SystemExit(main())
