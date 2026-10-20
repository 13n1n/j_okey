"""FastAPI app factory: dispatcher singleton over MQTT, static UI."""
from __future__ import annotations

import os
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from server.api import router as api_router
from server.dispatcher import Dispatcher
from server.robots_factory import PodmanRobotFactory
from server.transport import MqttTransport
from lib.models import MapGraph

STATIC = Path(__file__).parent / "static"


def create_app(map_file: str = "map/normal.json",
               mqtt_host: str | None = None,
               name: str | None = None) -> FastAPI:
    """`name` keys the memoized dispatcher singleton: the server uses the map
    name; tests pass unique names to get isolated instances."""
    map_graph = MapGraph.load(map_file)

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        transport = MqttTransport(mqtt_host or os.environ.get("MQTT_HOST", "mosquitto"))
        transport.start()
        dispatcher = Dispatcher(name or map_graph.name, map_graph, transport)
        app.state.factory = PodmanRobotFactory(dispatcher, map_graph,
                                               map_name=map_graph.name)
        app.state.dispatcher = dispatcher
        yield
        transport.stop()

    app = FastAPI(title="j-okey dispatcher", lifespan=lifespan)
    app.include_router(api_router)

    @app.get("/")
    def index() -> FileResponse:
        return FileResponse(STATIC / "index.html")

    app.mount("/static", StaticFiles(directory=STATIC), name="static")
    return app


app = create_app()
