"""Map canvas: plotly figure of walls, edges, cells, robots (circle + forward eye)."""
from __future__ import annotations

import math

import plotly.graph_objects as go

NODE_COLORS = {"parking": "#7bd88f", "target": "#ffb454", "path": "#5c6370"}
ROBOT_RADIUS = 0.35
EYE_OFFSET = 0.45


def build_figure(world: dict, robots: dict[str, dict], selected: str) -> go.Figure:
    fig = go.Figure()
    b = world["bounds"]
    fig.add_shape(type="rect", x0=b["x0"], y0=b["y0"], x1=b["x1"], y1=b["y1"],
                  line=dict(color="#e06c75", width=3), fillcolor="#16181d")
    ex, ey = [], []
    nodes = world_nodes(world)
    for a, bb in world["edges"]:
        ex += [nodes[a]["x"], nodes[bb]["x"], None]
        ey += [nodes[a]["y"], nodes[bb]["y"], None]
    fig.add_trace(go.Scatter(x=ex, y=ey, mode="lines", line=dict(color="#3b4048", width=2),
                             hoverinfo="skip", name="edges"))
    nodes = world_nodes(world)
    for ntype, color in NODE_COLORS.items():
        pts = [n for n in nodes.values() if n["type"] == ntype]
        if not pts:
            continue
        fig.add_trace(go.Scatter(
            x=[p["x"] for p in pts], y=[p["y"] for p in pts], mode="markers+text",
            text=[p["id"] for p in pts], textposition="bottom center",
            textfont=dict(size=7, color="#6b7280"),
            marker=dict(size=11 if ntype == "path" else 15, color=color,
                        line=dict(width=2, color="#1d2127") if ntype == "path" else None),
            name=ntype, hovertemplate="%{text}<extra></extra>"))
    for name, st in sorted(robots.items()):
        pos = st.get("mobileRobotPosition", {})
        if pos.get("x") is None:
            continue
        x, y, th = pos["x"], pos["y"], pos.get("theta", 0.0)
        is_sel = name == selected
        fig.add_shape(type="circle", xref="x", yref="y",
                      x0=x - ROBOT_RADIUS, y0=y - ROBOT_RADIUS,
                      x1=x + ROBOT_RADIUS, y1=y + ROBOT_RADIUS,
                      line=dict(color="#61afef" if not is_sel else "#e5c07b", width=3 if is_sel else 2),
                      fillcolor="#61afef" if not is_sel else "#e5c07b", opacity=0.85)
        fig.add_trace(go.Scatter(
            x=[x + EYE_OFFSET * math.cos(th)], y=[y + EYE_OFFSET * math.sin(th)],
            mode="markers", marker=dict(size=7, color="#0b0d10"),
            hoverinfo="skip", showlegend=False))
        fig.add_trace(go.Scatter(
            x=[x], y=[y], mode="text", text=[f"{name}<br>{st.get('operatingMode', '')}"],
            textfont=dict(size=9, color="#e5c07b" if is_sel else "#abb2bf"),
            textposition="top center", hoverinfo="skip", showlegend=False))
    fig.update_layout(
        template="plotly_dark",
        margin=dict(l=10, r=10, t=30, b=10),
        xaxis=dict(range=[b["x0"] - 0.6, b["x1"] + 0.6], scaleratio=1, constrain="domain"),
        yaxis=dict(range=[b["y0"] - 0.6, b["y1"] + 0.6], scaleanchor="x", scaleratio=1),
        showlegend=True, legend=dict(font=dict(size=9), orientation="h", y=1.12),
        uirevision="map",
    )
    return fig


def world_nodes(world: dict) -> dict:
    return {n["id"]: n for n in world["nodes"]}
