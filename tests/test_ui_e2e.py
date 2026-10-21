"""Browser-level check of the full pipeline UI (canvas, AJAX, buttons).
Robots are the conftest fakes; the out-of-scope container/MQTT layer is
mocked, the server itself is real (uvicorn in a thread)."""
import threading
import time

import pytest

from lib.rpc import AgvPosition, State
from server.api import MAP
from server.dispatcher import Dispatcher

pytest.importorskip("playwright.sync_api")
from playwright.sync_api import sync_playwright  # noqa: E402

from tests.conftest import WIRE_CONTROLS, install_fake_robots  # noqa: E402


@pytest.fixture(scope="module")
def base_url():
    import uvicorn
    from _pytest.monkeypatch import MonkeyPatch

    with MonkeyPatch.context() as mp:
        app = install_fake_robots(mp)
        config = uvicorn.Config(app, host="127.0.0.1", port=0, log_level="warning")
        server = uvicorn.Server(config)
        thread = threading.Thread(target=server.run, daemon=True)
        thread.start()
        while not server.started:
            thread.join(0.05)
        yield f"http://127.0.0.1:{server.servers[0].sockets[0].getsockname()[1]}"
        server.should_exit = True


def test_ui_full_pipeline(base_url):
    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch()
        page = browser.new_page()
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto(base_url, wait_until="domcontentloaded")  # app polls -> never networkidle

        # fleet starts empty; add one robot through the real button
        page.click("#add-robot-btn")
        page.wait_for_function(
            "() => document.querySelectorAll('#fleet-tbody tr').length === 1", timeout=10000)

        # canvas is painted (map edges/nodes render)
        painted = page.evaluate("""() => {
            const c = document.getElementById('map-canvas');
            const d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data;
            let n = 0; for (let i = 3; i < d.length; i += 4) if (d[i] > 0) n++; return n;
        }""")
        assert painted > 3000

        # spawn event via the real button; orange route line must appear on canvas
        page.click("#spawn-event-btn")
        page.wait_for_function(
            "() => fetch('/api/state').then(r => r.json()).then(d => "
            "d.robots.some(x => x.route.length > 1))", timeout=10000)

        orange = page.evaluate("""() => {
            const c = document.getElementById('map-canvas');
            const d = c.getContext('2d').getImageData(0, 0, c.width, c.height).data;
            let n = 0;
            for (let i = 0; i < d.length; i += 4)
                if (d[i] > 200 && d[i+1] > 120 && d[i+1] < 190 && d[i+2] < 60) n++;
            return n;
        }""")
        assert orange > 50

        # statistics page: switches the main area to the pod table, and back
        page.click("#stats-view-btn")
        page.wait_for_function(
            "() => document.querySelectorAll('#stats-tbody tr').length === 1", timeout=10000)
        assert "cpu free" in page.inner_text("#stats-view")
        assert page.evaluate(
            "() => document.getElementById('map-canvas').style.display === 'none'")
        page.click("#map-view-btn")
        assert page.evaluate(
            "() => document.getElementById('map-canvas').style.display === 'block'")

        # selection works
        page.click("#fleet-tbody tr:first-child td")
        assert "name:" in page.inner_text("#inspector-content")

        # free the robot: fake robots never drive, so feed the completion
        # state a real one would send (same process -> same dispatcher)
        snap = page.evaluate("() => fetch('/api/state').then(r => r.json())")
        serial, here = snap["robots"][0]["serial"], snap["robots"][0]["lastNodeId"]
        n = MAP.node(here)
        Dispatcher(MAP.name, map_graph=MAP)._on_state(serial, State(
            serial_number=serial, program_id="", last_node_id=here,
            agv_position=AgvPosition(x=n.x, y=n.y, theta=0.0)))

        # directed order: with the robot selected, clicking node n00 sends
        # that robot there (click-to-spawn without selection is api-covered)
        canvas = page.locator("#map-canvas").bounding_box()
        pt = page.evaluate("() => window.renderer.toCanvas(0.5, 4.5)")  # n00
        page.mouse.click(canvas["x"] + pt["px"], canvas["y"] + pt["py"])
        page.wait_for_function(
            "() => fetch('/api/state').then(r => r.json())"
            ".then(d => d.robots.some(x => x.goal === 'n00'))", timeout=10000)

        # empty canvas click clears the selection
        page.mouse.click(canvas["x"] + canvas["width"] - 5, 5)
        page.wait_for_function(
            "() => document.getElementById('inspector-content').textContent"
            ".includes('No robot selected')", timeout=5000)

        # pause events toggles active class via real API roundtrip
        page.click("#pause-events-btn")
        page.wait_for_function(
            "() => document.getElementById('pause-events-btn').classList.contains('active')",
            timeout=10000)
        page.click("#pause-events-btn")

        browser.close()
    assert not errors, f"browser errors: {errors[:5]}"


def _wire_has(**fields) -> bool:
    return any(all(c.get(k) == v for k, v in fields.items())
               for msgs in WIRE_CONTROLS.values() for c in msgs)


def test_ui_manual_control_and_map_switch(base_url):
    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch()
        page = browser.new_page()
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto(base_url, wait_until="domcontentloaded")

        # the first test left its robot busy: its Take Control is disabled
        page.click("#fleet-tbody tr:first-child td")
        page.wait_for_function(
            "() => [...document.querySelectorAll('#inspector-content button')]"
            ".some(b => b.textContent === 'Take Control' && b.disabled)", timeout=10000)

        # a robot to drive: take control is idle-robots-only -> pick an idle one
        page.click("#add-robot-btn")
        page.wait_for_function(
            "() => document.querySelectorAll('#fleet-tbody tr').length === 2", timeout=10000)
        serial = page.evaluate(
            "() => fetch('/api/state').then(r => r.json())"
            ".then(d => d.robots.find(x => x.status === 'idle').serial)")
        page.locator("#fleet-tbody tr", has_text=serial).first.click()
        page.click("text=Take Control")
        page.wait_for_function(
            "() => document.getElementById('inspector-content').textContent"
            ".includes('Release Control')", timeout=10000)

        # WASD relays to the robot wire: 'a' turns (+5 deg per step), 'w' drives
        WIRE_CONTROLS.clear()
        page.keyboard.down("a")
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and not _wire_has(turn=5):
            time.sleep(0.05)
        page.keyboard.up("a")
        assert _wire_has(turn=5), "one A press must rotate at least 5 deg"
        page.keyboard.down("w")
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and not _wire_has(move=1):
            time.sleep(0.05)
        page.keyboard.up("w")
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline and not _wire_has(move=0):
            time.sleep(0.05)  # keyup stops the robot
        assert _wire_has(move=1) and _wire_has(move=0)

        # release, then back to "Take Control"
        page.click("text=Release Control")
        page.wait_for_function(
            "() => fetch('/api/state').then(r => r.json())"
            ".then(d => d.robots[0].status !== 'control')", timeout=10000)

        # map dropdown: switching soft-reloads (fleet swept, window reloaded)
        page.select_option("#map-select", "hardcore")
        page.wait_for_function(
            "() => fetch('/api/map').then(r => r.json()).then(m => m.name === 'hardcore')",
            timeout=10000)
        page.wait_for_function(
            "() => document.getElementById('map-select').value === 'hardcore'",
            timeout=10000)
        page.wait_for_function(
            "() => fetch('/api/state').then(r => r.json()).then(d => d.robots.length === 0)",
            timeout=10000)
        # and back, so later runs (and the stats page) start clean
        page.select_option("#map-select", "normal")
        page.wait_for_function(
            "() => fetch('/api/map').then(r => r.json()).then(m => m.name === 'normal')",
            timeout=10000)

        browser.close()
    assert not errors, f"browser errors: {errors[:5]}"
