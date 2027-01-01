"""FastAPI mission server.

Robots (Webots controllers, stdlib only) talk plain HTTP:   POST /robot/update  -> command
Dashboard / viewer:  GET /state (poll)  and  WS /ws/dashboard (push, 2 Hz).

Run from the project root (venv active):   uvicorn server.app:app --port 8000
Then open http://127.0.0.1:8000 for the live map.
"""
from __future__ import annotations

import asyncio
import os
from typing import Any, Callable, Dict

from fastapi import Body, FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import FileResponse

from .mission import Mission

STATIC = os.path.join(os.path.dirname(os.path.abspath(__file__)), "static")


def create_app(mission_factory: Callable[[], Mission] = Mission) -> FastAPI:
    app = FastAPI(title="RESQ mission server")
    app.state.mission = mission_factory()

    @app.get("/health")
    def health() -> Dict[str, Any]:
        m = app.state.mission
        return {"ok": True, "robots": list(m.robots), "coverage": round(m.coverage(), 4), "run": m.run_dir}

    @app.post("/robot/update")
    def robot_update(msg: Dict[str, Any] = Body(...)) -> Dict[str, Any]:
        return app.state.mission.on_update(msg)

    @app.get("/state")
    def state() -> Dict[str, Any]:
        return app.state.mission.snapshot()

    @app.post("/mission/reset")
    def reset(body: Dict[str, Any] = Body(default={})) -> Dict[str, Any]:
        plan = body.get("plan")
        if plan not in (None, "floorplans/resq_v0.txt", "floorplans/resq_demo.txt"):
            plan = None
        app.state.mission.reset(plan)
        return {"ok": True, "run": app.state.mission.run_dir}

    @app.post("/mission/start")
    def start() -> Dict[str, Any]:
        app.state.mission.start()
        return {"ok": True}

    @app.post("/mission/alert")
    def alert(body: Dict[str, Any] = Body(...)) -> Dict[str, Any]:
        app.state.mission.alert(str(body.get("text", "")))
        return {"ok": True}

    @app.post("/robot/{name}/fail")
    def fail(name: str) -> Dict[str, Any]:
        return {"ok": app.state.mission.fail(name)}

    @app.websocket("/ws/dashboard")
    async def ws_dashboard(ws: WebSocket) -> None:
        await ws.accept()
        try:
            while True:
                await ws.send_json(await asyncio.to_thread(app.state.mission.snapshot))
                await asyncio.sleep(0.5)
        except (WebSocketDisconnect, RuntimeError):
            pass

    @app.get("/")
    def index() -> FileResponse:
        return FileResponse(os.path.join(STATIC, "index.html"))

    return app


app = create_app()
