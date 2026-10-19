"""Streamlit GUI: map canvas (left), robot inspector / fleet stats (right)."""
from __future__ import annotations

import sys

import streamlit as st

sys.path.insert(0, "/app")
from gui.canvas import build_figure
from gui.mqtt_client import GuiMqtt

st.set_page_config(page_title="j_okey warehouse", layout="wide")

MANUAL_MS = 500


@st.cache_resource
def client() -> GuiMqtt:
    import os
    return GuiMqtt(os.environ.get("MQTT_HOST", "mosquitto"))


try:
    from streamlit_autorefresh import st_autorefresh
    st_autorefresh(interval=1000, key="tick")
except ImportError:
    pass

gui = client()
snap = gui.snapshot()
world = snap["world"]

st.title("j_okey - warehouse robot simulation (VDA5050)")

if not world:
    st.info("Waiting for orchestrator world message...")
    st.stop()

robots = snap["robots"]
names = sorted(robots)
fleet = {r["name"]: r for r in snap["fleet"]}
conn = snap["connections"]

left, right = st.columns([3, 1])
with left:
    selected = st.selectbox("Robot", ["(none)"] + names,
                            index=0 if not names or st.session_state.get("sel") not in names else names.index(st.session_state.get("sel")) + 1)
    st.session_state["sel"] = None if selected == "(none)" else selected
    st.plotly_chart(build_figure(world, robots, selected or ""), use_container_width=True)

with right:
    st.subheader("Fleet" if selected == "(none)" else f"Inspector: {selected}")
    if selected == "(none)":
        rows = []
        for n in names:
            f = fleet.get(n, {})
            rows.append({
                "robot": n,
                "status": f.get("status", "offline" if conn.get(n) != "ONLINE" else "?"),
                "position": f.get("position", ""),
                "order": f.get("orderId", ""),
                "goal": f.get("goal", ""),
                "errors": ",".join(f.get("errors", [])) or "-",
            })
        st.table(rows if rows else [{"info": "no robots yet, add one"}])
        if st.button("Add robot", type="primary", disabled=len(world.get("nodes", [])) == 0):
            gui.control({"type": "addRobot"})
            st.toast("spawn requested (takes a few seconds)")
        st.caption("Robots spawn on a free parking cell. Dark workshop keeps them moving.")
    else:
        st_ = robots.get(selected, {})
        pos = st_.get("mobileRobotPosition", {})
        c1, c2 = st.columns(2)
        c1.metric("status", fleet.get(selected, {}).get("status", "?"))
        c2.metric("mode", st_.get("operatingMode", "?"))
        st.write(f"pos: ({pos.get('x', 0):.2f}, {pos.get('y', 0):.2f})  "
                 f"theta: {pos.get('theta', 0):.2f}")
        st.write(f"order: {st_.get('orderId') or '-'}  "
                 f"last node: {st_.get('lastNodeId', '-')}  "
                 f"driving: {st_.get('driving', False)}")
        errs = st_.get("errors", [])
        st.error("; ".join(e.get("errorType", "?") for e in errs) or "no errors")

        st.markdown("**Manual control** (keys W/S/A/D, 0.5 s per press)")
        b1, b2, b3 = st.columns(3)
        def drive(direction):
            gui.instant_action(selected, "manualDrive",
                               {"direction": direction, "durationMs": MANUAL_MS})
        if b2.button("W forward", key="btn_w", on_click=drive, args=("forward",)):
            pass
        if b1.button("A left", key="btn_a", on_click=drive, args=("left",)):
            pass
        if b3.button("D right", key="btn_d", on_click=drive, args=("right",)):
            pass
        if b1.button("S backward", key="btn_s", on_click=drive, args=("backward",)):
            pass
        try:
            from streamlit_shortcuts import add_shortcuts
            add_shortcuts(btn_w="w", btn_a="a", btn_d="d", btn_s="s")
        except ImportError:
            pass

        st.markdown("**Actions**")
        a1, a2, a3 = st.columns(3)
        if a1.button("Stop", key="act_stop"):
            gui.instant_action(selected, "stop")
        if a2.button("Resume auto", key="act_resume"):
            gui.instant_action(selected, "resume")
        if a3.button("Simulate stuck", key="act_fault"):
            gui.instant_action(selected, "injectFault")
        a1, a2, _ = st.columns(3)
        if a1.button("Clear fault", key="act_clear"):
            gui.instant_action(selected, "clearFault")
        if a2.button("Remove robot", key="act_release"):
            st.session_state["confirm_release"] = True
        if st.session_state.get("confirm_release"):
            st.warning(f"Removing {selected} wipes its current task and pod. Continue?")
            c1, c2 = st.columns(2)
            if c1.button("Yes, remove", key="rm_yes", type="primary"):
                gui.control({"type": "removeRobot", "name": selected})
                st.session_state["sel"] = None
                st.session_state["confirm_release"] = False
            if c2.button("Cancel", key="rm_no"):
                st.session_state["confirm_release"] = False

st.caption(f"map: {world.get('map', '?')} | robots: {len(names)} | "
           f"connection states: {sum(1 for v in conn.values() if v == 'ONLINE')}/{len(conn)} online")
