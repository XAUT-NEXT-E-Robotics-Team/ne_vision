"""Optional end-to-end test with an isolated daemon, mock and headless Chrome."""

import json
import os
import secrets
import subprocess
import struct  # [AI实现]
import sys
import tempfile
import time
import urllib.request
from pathlib import Path

from playwright.sync_api import sync_playwright

root = Path(__file__).resolve().parents[1]
# === [AI实现] 开始 ===
# 可以在现有守护进程旁独立验证，空通道名使用 Playwright 自带浏览器。
port = int(os.getenv("NV_TEST_PORT", "9527"))
channel = os.getenv("NV_TEST_CHROME_CHANNEL", "chrome") or None
url = f"http://127.0.0.1:{port}"
# === [AI实现] 结束 ===
with tempfile.TemporaryDirectory(dir="/tmp") as directory:
    tmp = Path(directory)
    token = secrets.token_hex()
    cfg = tmp / "daemon.yaml"
    cfg.write_text(
        (root / "daemon/daemon.yaml")
        .read_text()
        .replace("0.0.0.0", "127.0.0.1")
        .replace("port: 9527", f"port: {port}")  # [AI实现]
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
                    assert json.load(r)["port"] == port  # [AI实现]
                break
            except OSError:
                time.sleep(0.1)
        with sync_playwright() as pw:
            browser = pw.chromium.launch(channel=channel, headless=True)  # [AI实现]
            page = browser.new_page(viewport=dict(width=1366, height=830))
            errors = []
            page.on("pageerror", lambda e: errors.append(str(e)))
            page.set_default_timeout(5000)
            # === [AI实现] 开始 ===
            # 直接检查相机画布的实际绘制坐标，故意拖慢解码以覆盖跨帧情况。
            page.add_init_script("""
              const decode = window.createImageBitmap;
              window.createImageBitmap = async (...args) => {
                await new Promise(r => setTimeout(r, 65));
                return decode(...args);
              };
              const ctx = CanvasRenderingContext2D.prototype;
              const text = ctx.fillText, clear = ctx.clearRect, arc = ctx.arc;
              ctx.clearRect = function(...args) {
                if (this.canvas.closest(".camera")) window.impact = null;
                return clear.apply(this, args);
              };
              // 预测落点已移除文字标签，改为通过中心青色圆点坐标验证投影与同步。
              ctx.arc = function(x, y, r, ...rest) {
                if (this.canvas.closest(".camera") && x === 0 && y === 0 && r === 2) {
                  const {width:w, height:h} = this.canvas;
                  const m = this.getTransform(), k = Math.min(w/960,h/540);
                  window.impact = [(m.e-w/2)/k, (m.f-h/2)/k];
                }
                return arc.call(this, x, y, r, ...rest);
              };
              ctx.fillText = function(str, ...args) {
                if (this.canvas.closest(".camera") && str.includes(" ns "))
                  window.frameText = str;
                return text.call(this, str, ...args);
              };
            """)
            def check_impact():
                page.wait_for_function("""() => window.impact &&
                  Math.abs(impact[0]+56)<0.01 && Math.abs(impact[1]-28)<0.01""")
            # === [AI实现] 结束 ===
            page.goto(url)
            page.fill("input[name=token]", token)
            page.click(".login button")
            page.click(".actions button:first-of-type")
            page.get_by_text("蓝方", exact=True).wait_for()
            check_impact()  # [AI实现] 直播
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
            # === [AI实现] 开始 ===
            check_impact()
            previous = page.evaluate("window.frameText")
            # 只修改测试浏览器收到的回放副本，模拟残留的上一帧 AIM。
            def stale_aim(route):
                response = route.fetch()
                data = bytearray(response.body())
                offset = 0
                while offset < len(data):
                    kind, stamp, _, n = struct.unpack_from("<HQQI", data, offset + 6)
                    if kind == 5:
                        struct.pack_into("<Q", data, offset + 8, stamp - 1)
                    offset += 28 + n
                route.fulfill(response=response, body=bytes(data))
            page.route("**/seek?*", stale_aim)
            page.click('button[title="下一帧"]')
            page.wait_for_function(
                "prev => window.frameText !== prev && !window.impact", arg=previous
            )
            page.unroute("**/seek?*", stale_aim)
            page.click('button[title="下一帧"]')
            check_impact()
            # === [AI实现] 结束 ===
            page.click(".camera summary")
            page.get_by_text("2D 检测", exact=True).click()
            page.click(".camera summary")
            page.click(".curves summary")
            # === [AI实现] 开始 ===
            assert page.locator(".series input").count() == 27
            for field in ("imm_phase", "imm_mu0", "imm_mu1", "imm_mu2",
                          "model_nis", "motion_cov_std"):
                assert field in page.locator(".series").inner_text()
            # === [AI实现] 结束 ===
            page.click(".curves summary")
            page.click('button[title="日志"]')
            page.get_by_text("Synthetic frame 0", exact=False).first.wait_for()
            page.click(".drawer header button")
            page.click('button[title="设置"]')
            # === [AI实现] 开始 ===
            # 设置面板默认显示源文件，再切换到表单检查新参数。
            raw = page.input_value(".raw")
            assert "<SHARE_DIR>" in raw and "sync_jitter_ms" in raw
            page.get_by_text("表单模式", exact=True).click()
            for field in ("imu_angle_std_deg", "sync_jitter_ms", "tau_z", "tau_R",
                          "m0_S_a", "m0_S_beta", "m1_S_a", "m1_S_beta",
                          "m2_S_a", "m2_S_beta"):
                assert page.locator(".modal").get_by_text(field, exact=True).count() == 1
            # === [AI实现] 结束 ===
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
