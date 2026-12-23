"""
agentic logistics 중앙 관제 Python 웹 서버 진입점 (FastAPI).

실행 방법:
  uvicorn main:app --reload --host 0.0.0.0 --port 8000

접속 주소:
  - 웹 제어 대시보드: http://localhost:8000/
  - API 자동 문서(Swagger UI): http://localhost:8000/docs
"""

from __future__ import annotations

import asyncio
from contextlib import asynccontextmanager
from pathlib import Path

from fastapi import FastAPI
from fastapi.responses import FileResponse
from fastapi.staticfiles import StaticFiles

from adapters.factory import create_adapter_bundle
from api.routes import router as api_router
from api.websocket import ConnectionManager
from config import ServerConfig, settings
from core.robodk_twin import RoboDKDigitalTwin
from core.state_machine import FactoryCoordinator
from core.voice_bridge import VoiceCommandService

BASE_DIR = Path(__file__).resolve().parent
STATIC_DIR = BASE_DIR / "static"


def create_app(cfg: ServerConfig | None = None) -> FastAPI:
    app_cfg = cfg or settings

    @asynccontextmanager
    async def lifespan(app: FastAPI):
        ws_manager = ConnectionManager()
        adapters, mock_runtime = create_adapter_bundle(app_cfg)
        robodk_twin = RoboDKDigitalTwin(app_cfg)
        coordinator = FactoryCoordinator(
            cfg=app_cfg,
            adapters=adapters,
            broadcast_fn=ws_manager.broadcast,
            robodk_twin=robodk_twin,
        )
        voice_service = VoiceCommandService(
            llm_mode=app_cfg.voice_llm_mode,
            model=app_cfg.voice_llm_model,
        )
        if adapters.ros2_bridge is not None:
            voice_service.attach_ros2_service(
                adapters.ros2_bridge,
                coordinator,
                asyncio.get_running_loop(),
                service_name=app_cfg.ros2_voice_submit_service,
            )
            robodk_twin.attach_ros2_bridge(
                adapters.ros2_bridge,
                dobot_pose_topic=app_cfg.ros2_dobot_pose_topic,
                waffle_odom_topic=app_cfg.robodk_waffle_odom_topic,
            )

        app.state.config = app_cfg
        app.state.ws_manager = ws_manager
        app.state.adapters = adapters
        app.state.mock_runtime = mock_runtime
        app.state.robodk_twin = robodk_twin
        app.state.coordinator = coordinator
        app.state.voice_service = voice_service

        yield

        robodk_twin.close()
        adapters.close()

    app = FastAPI(
        title="agentic logistics 중앙 관제 서버",
        description=(
            "Whisper+LLM JSON 입력 및 웹 수동 버튼 Fallback을 지원하며, "
            "Depth 카메라 좌표 변환 -> Dobot Pick & Place -> 컨베이어 벨트 이송 -> "
            "SO-ARM(ACT/Diffusion) 트리거 -> (선택) TurtleBot 복귀를 순차 관제합니다."
        ),
        version="0.1.0",
        lifespan=lifespan,
    )

    app.include_router(api_router)

    if STATIC_DIR.exists():
        app.mount("/static", StaticFiles(directory=str(STATIC_DIR)), name="static")

    @app.get("/", include_in_schema=False)
    async def serve_dashboard() -> FileResponse:
        return FileResponse(STATIC_DIR / "index.html")

    return app


app = create_app()


if __name__ == "__main__":
    import uvicorn

    uvicorn.run("main:app", host=settings.host, port=settings.port, reload=True)
