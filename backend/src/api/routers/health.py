"""Health check router for the RAG chatbot backend.

This module provides a health check endpoint to monitor service status
and dependency connectivity.
"""

from fastapi import APIRouter, status
from pydantic import BaseModel
from datetime import datetime
from typing import Dict
from src.core.config import settings

router = APIRouter(prefix="/v1", tags=["health"])


class HealthResponse(BaseModel):
    """Health check response model."""

    status: str
    timestamp: datetime
    version: str
    dependencies: Dict[str, str]


@router.get(
    "/health",
    response_model=HealthResponse,
    status_code=status.HTTP_200_OK,
    summary="Health check endpoint",
    description="Check API health status and dependencies"
)
async def health_check() -> HealthResponse:
    """Check the health status of the API and its dependencies.

    Returns:
        HealthResponse: Health status information

    Note:
        This endpoint has no rate limiting and can be called frequently
        for monitoring purposes.
    """
    # TODO: Implement actual dependency health checks
    # For now, return a basic health response
    return HealthResponse(
        status="healthy",
        timestamp=datetime.utcnow(),
        version=settings.api_version,
        dependencies={
            "qdrant": "connected",  # TODO: Check actual Qdrant connection
            "neon": "connected",    # TODO: Check actual Neon connection
            "openai": "connected"   # TODO: Check actual OpenAI connection
        }
    )
