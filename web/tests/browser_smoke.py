"""Optional end-to-end test with an isolated daemon, mock and headless Chrome."""

import json
import os
import secrets
import subprocess
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

from playwright.sync_api import sync_playwright

root = Path(__file__).resolve().parents[1]
url = "http://127.0.0.1:9527"
with tempfile.TemporaryDirectory(dir="/tmp") as directory:
    tmp = Path(directory)
    token = secrets.token_hex()
    cfg = tmp / "daemon.yaml"
    cfg.write_text(
        (root / "daemon/daemon.yaml")
        .read_text()
        .replace("0.0.0.0", "127.0.0.1")
        .replace("~/ne_vision_data", directory)
        .replace("/tmp/ne_vision_debug.sock", directory + "/socket")
        .replace("install/bin/ne_vision_reality", sys.executable)
        .replace(
            "args: []",
            "args: "
            + json.dumps(["-m", "web.daemon.mock_producer", directory + "/socket"]),
        )
    )
    server = subprocess.Popen(
        [root / "start.sh"],
        cwd=root,
        env=dict(os.environ, NV_WEB_TOKEN=token, NV_DAEMON_CONFIG=str(cfg)),
    )
    try:
        for _ in range(80):
            if server.poll() is not None:
                raise RuntimeError("daemon exited")
            try:
                with urllib.request.urlopen(url + "/api/health", timeout=1) as r:
                    assert json.load(r)["port"] == 9527
                break
            except OSError:
                time.sleep(0.1)
        with sync_playwright() as pw:
            browser = pw.chromium.launch(channel="chrome", headless=True)
            page = browser.new_page(viewport=dict(width=1366, height=830))
            errors = []
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.set_default_timeout(5000)
            page.goto(url)
            page.fill("input[name=token]", token)
            page.click(".login button")
            page.click(".actions button:first-of-type")
            page.get_by_text("蓝方", exact=True).wait_for()
            page.click(".actions button:nth-of-type(3)")
            page.wait_for_timeout(1300)
            page.click(".actions button:nth-of-type(3)")
            page.wait_for_selector(
                ".timeline select option:nth-child(2)", state="attached"
            )
            page.click(".actions button:first-of-type")
            page.get_by_text("启动", exact=True).wait_for()
            page.locator(".timeline select").first.select_option(index=1)
            page.get_by_text("蓝方", exact=True).wait_for()
            page.click('button[title="下一帧"]')
            page.click(".camera summary")
            page.get_by_text("2D 检测", exact=True).click()
            page.click(".camera summary")
            page.click(".curves summary")
            assert page.locator(".series input").count() == 20
            page.click(".curves summary")
            page.click('button[title="日志"]')
            page.get_by_text("Synthetic frame 0", exact=False).first.wait_for()
            page.click(".drawer header button")
            page.click('button[title="设置"]')
            page.get_by_text("原始 YAML").click()
            assert "<SHARE_DIR>" in page.input_value(".raw")
            page.click(".modal header button")
            for width, height in [(1366, 830), (768, 880), (390, 844), (360, 740)]:
                page.set_viewport_size(dict(width=width, height=height))
                page.wait_for_timeout(300)
                print(
                    width,
                    page.locator(".pills").inner_text(),
                    page.locator(".pills").bounding_box(),
                    page.locator(".camera canvas").bounding_box(),
                    flush=True,
                )
                assert page.evaluate(
                    "document.documentElement.scrollWidth <= innerWidth"
                )
                assert page.locator(".pills").bounding_box()["y"] < 100
                if width < 768:
                    page.click(".tabs button:nth-child(2)")
                    page.click(".status button")
                    page.get_by_text("Mock camera", exact=True).wait_for()
                    page.click(".status button")
                    page.click(".tabs button:first-child")
            assert not errors, errors
            browser.close()
    finally:
        server.terminate()
        server.wait(timeout=12)
