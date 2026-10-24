"""Browser-level check of the full pipeline UI (canvas, AJAX, buttons).
Robots are the conftest fakes; the out-of-scope container/MQTT layer is
mocked, the server itself is real (uvicorn in a thread)."""
import threading
import time

import pytest

from lib.models import MapGraph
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


@pytest.fixture(scope="module")
def archive_url(base_url):  # after the normal-map tests: swap the world
    import uvicorn
    from _pytest.monkeypatch import MonkeyPatch

    with MonkeyPatch.context() as mp:
        app = install_fake_robots(mp)
        import server.api as api_mod
        mp.setattr(api_mod, "MAP", MapGraph.load("map/archive.json"))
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

        # the auto button: toggles locally (highlight + label) and the JS
        # refill posts spawns until roughly one task per robot is queued
        before = page.evaluate(
            "() => fetch('/api/tasks').then(r => r.json()).length")
        page.click("#auto-events-btn")
        page.wait_for_function(
            "() => document.getElementById('auto-events-btn').textContent === 'pause'"
            " && document.getElementById('auto-events-btn').classList.contains('active')",
            timeout=10000)
        page.wait_for_function(
            "(n) => fetch('/api/tasks').then(r => r.json()).then(t => t.length > n)",
            arg=before, timeout=10000)
        page.click("#auto-events-btn")
        page.wait_for_function(
            "() => document.getElementById('auto-events-btn').textContent === 'auto'"
            " && !document.getElementById('auto-events-btn').classList.contains('active')",
            timeout=10000)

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


def test_ui_stuck_say_and_unstable_link(base_url):
    """The three fleet-ops widgets: the stuck flag, the QoS 0 speech bubble
    and the unstable-link checkbox on the stats page."""
    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch()
        page = browser.new_page()
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto(base_url, wait_until="domcontentloaded")

        # fresh fleet (the map-switch test swept it): one idle robot
        page.click("#add-robot-btn")
        page.wait_for_function(
            "() => document.querySelectorAll('#fleet-tbody tr').length === 1", timeout=10000)
        serial = page.evaluate(
            "() => fetch('/api/state').then(r => r.json()).then(d => d.robots[0].serial)")

        # stuck: red button on the inspector, green 'unstuck' once flagged
        page.locator("#fleet-tbody tr:first-child td").first.click()
        stuck = page.get_by_role("button", name="stuck", exact=True)
        page.wait_for_function(
            "() => [...document.querySelectorAll('#inspector-content button')]"
            ".some(b => b.textContent === 'stuck')", timeout=10000)
        assert "last msg:" in page.inner_text("#inspector-content")
        stuck.click()
        page.wait_for_function(
            "(s) => fetch('/api/state').then(r => r.json())"
            ".then(d => d.robots.find(x => x.serial === s).status === 'stuck')",
            arg=serial, timeout=10000)
        unstuck = page.get_by_role("button", name="unstuck", exact=True)
        assert "btn-green" in unstuck.get_attribute("class")
        unstuck.click()
        page.wait_for_function(
            "(s) => fetch('/api/state').then(r => r.json())"
            ".then(d => d.robots.find(x => x.serial === s).status === 'idle')",
            arg=serial, timeout=10000)

        # say (QoS 0): typed in the inspector; the robot echoes the bubble
        # with its telemetry — feed that state the way a real robot would
        page.fill("#say-input", "hi e2e")
        page.click("#say-btn")
        d = Dispatcher(MAP.name, map_graph=MAP)
        n = MAP.node("n22")
        d._on_state(serial, State(serial_number=serial, last_node_id="n22",
                                  saying="hi e2e",
                                  agv_position=AgvPosition(x=n.x, y=n.y, theta=0.0)))
        page.wait_for_function(
            "() => fetch('/api/state').then(r => r.json())"
            ".then(d => d.robots[0].saying === 'hi e2e')", timeout=10000)
        # the bubble renders on the map canvas (view never left the map)

        # unstable link: checkbox column on the stats page
        page.click("#stats-view-btn")
        page.wait_for_selector("#stats-tbody input[type=checkbox]", timeout=10000)
        page.check("#stats-tbody input[type=checkbox]")
        page.wait_for_function(
            "(s) => fetch('/api/state').then(r => r.json())"
            ".then(d => d.robots.find(x => x.serial === s).unstable === true)",
            arg=serial, timeout=10000)
        page.uncheck("#stats-tbody input[type=checkbox]")
        page.wait_for_function(
            "(s) => fetch('/api/state').then(r => r.json())"
            ".then(d => d.robots.find(x => x.serial === s).unstable === false)",
            arg=serial, timeout=10000)

        browser.close()
    assert not errors, f"browser errors: {errors[:5]}"


def test_ui_boots_without_secure_context(archive_url):
    """Plain http on a LAN IP is not a secure context: crypto.randomUUID
    is undefined there. The UI must still boot and the tape console must
    work with the fallback session id."""
    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch()
        page = browser.new_page()
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.add_init_script("delete Crypto.prototype.randomUUID;")
        page.goto(archive_url, wait_until="domcontentloaded")

        assert page.evaluate("() => typeof crypto.randomUUID") == "undefined"
        page.wait_for_function(
            "() => document.getElementById('map-select').options.length >= 3",
            timeout=10000)  # init ran: the dropdown is populated
        page.wait_for_function(
            "() => !document.getElementById('console-view-btn').hidden",
            timeout=10000)

        # the console works with the fallback session id
        page.keyboard.press("Backquote")
        page.wait_for_function(
            "() => !document.getElementById('console-view').hidden", timeout=5000)
        page.keyboard.type("list")
        page.keyboard.press("Enter")
        page.wait_for_function(
            "() => window.app.consoleUI.text().includes('/jokes/')",
            timeout=10000)

        browser.close()
    assert not errors, f"browser errors: {errors[:5]}"


def test_ui_tape_console(archive_url):
    errors = []
    with sync_playwright() as pw:
        browser = pw.chromium.launch()
        page = browser.new_page()
        page.on("console", lambda m: errors.append(m.text) if m.type == "error" else None)
        page.on("pageerror", lambda e: errors.append(str(e)))
        page.goto(archive_url, wait_until="domcontentloaded")

        # recorder+shelf map: the console button appears under stats
        page.wait_for_function(
            "() => !document.getElementById('console-view-btn').hidden",
            timeout=10000)

        # backquote opens the console; xterm is wired to the API session
        page.keyboard.press("Backquote")
        page.wait_for_function(
            "() => !document.getElementById('console-view').hidden", timeout=5000)
        page.keyboard.type("list")
        page.keyboard.press("Enter")
        page.wait_for_function(
            "() => window.app.consoleUI.text().includes('/discovery/')",
            timeout=10000)

        # an interactive write queues a tape fetch (no robots: it stays
        # pending) — the progress line still lands in the terminal
        page.keyboard.type("write /e2e.txt")
        page.keyboard.press("Enter")
        page.keyboard.type("hello console")
        page.keyboard.press("Enter")
        page.keyboard.press("Enter")  # empty line finalizes
        page.wait_for_function(
            "() => window.app.consoleUI.text().includes('fetching T')",
            timeout=10000)

        # backquote toggles back to the previous view (the map), and in again
        page.keyboard.press("Backquote")
        page.wait_for_function(
            "() => document.getElementById('console-view').hidden", timeout=5000)
        assert page.evaluate(
            "() => document.getElementById('map-canvas').style.display === 'block'")
        page.keyboard.press("Backquote")
        page.wait_for_function(
            "() => !document.getElementById('console-view').hidden", timeout=5000)

        # tapes ride the state snapshot: 10 shelves, 5 slots, all occupied
        assert page.evaluate(
            "() => fetch('/api/state').then(r => r.json()).then(d => "
            "Object.keys(d.tapes.shelves).length === 10 && "
            "Object.values(d.tapes.shelves).every(s => s.length === 5))")

        browser.close()
    assert not errors, f"browser errors: {errors[:5]}"
