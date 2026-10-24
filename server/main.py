"""FastAPI app factory: static UI. The dispatcher singleton (and its MQTT
wire) realizes itself on first request — nothing lives on app.state. The
lifespan is shutdown-only: any closing signal (SIGINT/SIGTERM -> uvicorn
-> lifespan) sweeps every spawned robot pod, so the server exits
gracefully."""
import sys
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

import server.api as api
from server.api import router as api_router

STATIC = Path(__file__).parent / "static"


@asynccontextmanager
async def lifespan(app: FastAPI):
    yield
    try:
        api.LinkFlapper.stop_all()  # late-bound: tests patch it; also kills
        # the flap threads before the pods they flap for are swept
        api.PodmanRobotFactory.cleanup()
    except Exception as e:  # noqa: BLE001 - shutdown must always complete
        print(f"graceful-exit cleanup failed: {e}", file=sys.stderr)


def create_app() -> FastAPI:
    app = FastAPI(title="j-okey dispatcher", lifespan=lifespan)
    app.include_router(api_router)

    @app.get("/")
    def index() -> FileResponse:
        return FileResponse(STATIC / "index.html")

    app.mount("/static", StaticFiles(directory=STATIC), name="static")
    return app


app = create_app()
