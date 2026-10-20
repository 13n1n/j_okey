"""FastAPI app factory: singleton dispatcher, sim clock, static UI."""
from __future__ import annotations

import asyncio
import os
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from server.api import router as api_router
from server.dispatcher import Dispatcher
from server.robots_factory import LocalRobotFactory, PodmanRobotFactory, RobotFactory
from server.transport import MemoryTransport, MqttTransport, Transport
from lib.models import MapGraph
from lib.world import TICK

STATIC = Path(__file__).parent / "static"
STARTUP_ROBOTS = [("fuzzy-waffle-40", "n22"), ("shiny-pelican-71", "n26")]


async def _clock(dispatcher) -> None:
    while True:
        dispatcher.tick(TICK)
        await asyncio.sleep(TICK)


def create_app(map_file: str = "map/normal.json",
               sim_mode: str | None = None,
               mqtt_host: str | None = None,
               name: str | None = None) -> FastAPI:
    """`name` keys the memoized dispatcher singleton: the server uses the map
    name; tests pass unique names to get isolated instances."""
    mode = sim_mode or os.environ.get("SIM_MODE", "local")
    map_graph = MapGraph.load(map_file)

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        transport: Transport
        factory: RobotFactory
        if mode == "podman":
            transport = MqttTransport(mqtt_host or os.environ.get("MQTT_HOST", "mosquitto"))
            transport.start()
        else:
            transport = MemoryTransport()
        dispatcher = Dispatcher(name or map_graph.name, map_graph, transport)
        factory = (PodmanRobotFactory(dispatcher, map_graph, map_name=map_graph.name)
                   if mode == "podman" else LocalRobotFactory(dispatcher))
        app.state.factory = factory
        app.state.dispatcher = dispatcher
        if isinstance(factory, LocalRobotFactory):
            for serial, node in STARTUP_ROBOTS:
                dispatcher.spawn_local_robot(serial, node)
        clock = asyncio.create_task(_clock(dispatcher))
        yield
        clock.cancel()
        try:
            await clock
        except asyncio.CancelledError:
            pass
        transport.stop()

    app = FastAPI(title="j-okey dispatcher", lifespan=lifespan)
    app.include_router(api_router)

    @app.get("/")
    def index() -> FileResponse:
        return FileResponse(STATIC / "index.html")

    app.mount("/static", StaticFiles(directory=STATIC), name="static")
    return app


app = create_app()
