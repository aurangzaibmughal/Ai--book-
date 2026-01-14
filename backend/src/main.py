"""FastAPI application entry point for the RAG chatbot backend.

This module initializes the FastAPI application, configures middleware,
and registers routers.
"""

from fastapi import FastAPI, Request, status
from fastapi.responses import JSONResponse
from datetime import datetime
import logging

from src.core.config import settings
from src.core.exceptions import ChatbotException
from src.api.middleware.cors import setup_cors
from src.api.middleware.rate_limit import setup_rate_limiting
from src.api.routers import health, chat

# Configure logging
logging.basicConfig(
    level=getattr(logging, settings.log_level.upper()),
    format="%(asctime)s - %(name)s - %(levelname)s - %(message)s"
)
logger = logging.getLogger(__name__)

# Initialize FastAPI application
app = FastAPI(
    title="RAG Chatbot API",
    description="REST API for the Physical AI Textbook RAG chatbot",
    version=settings.api_version,
    docs_url="/docs",
    redoc_url="/redoc",
    openapi_url="/openapi.json"
)

# Setup middleware
setup_cors(app)
setup_rate_limiting(app)


# Exception handlers
@app.exception_handler(ChatbotException)
async def chatbot_exception_handler(
    request: Request,
    exc: ChatbotException
) -> JSONResponse:
    """Handle custom chatbot exceptions.

    Args:
        request: FastAPI request object
        exc: Chatbot exception instance

    Returns:
        JSONResponse: Error response with appropriate status code
    """
    logger.error(
        f"ChatbotException: {exc.error_code} - {exc.message}",
        extra={"details": exc.details}
    )

    # Map error codes to HTTP status codes
    status_code_map = {
        "VALIDATION_ERROR": status.HTTP_400_BAD_REQUEST,
        "RATE_LIMIT_EXCEEDED": status.HTTP_429_TOO_MANY_REQUESTS,
        "VECTOR_SEARCH_FAILED": status.HTTP_500_INTERNAL_SERVER_ERROR,
        "LLM_ERROR": status.HTTP_500_INTERNAL_SERVER_ERROR,
        "DATABASE_ERROR": status.HTTP_500_INTERNAL_SERVER_ERROR,
    }

    return JSONResponse(
        status_code=status_code_map.get(
            exc.error_code,
            status.HTTP_500_INTERNAL_SERVER_ERROR
        ),
        content={
            "error_code": exc.error_code,
            "message": exc.message,
            "details": exc.details,
            "timestamp": datetime.utcnow().isoformat() + "Z"
        }
    )


@app.exception_handler(Exception)
async def general_exception_handler(
    request: Request,
    exc: Exception
) -> JSONResponse:
    """Handle unexpected exceptions.

    Args:
        request: FastAPI request object
        exc: Exception instance

    Returns:
        JSONResponse: Generic error response
    """
    logger.exception(f"Unexpected error: {str(exc)}")

    return JSONResponse(
        status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
        content={
            "error_code": "INTERNAL_ERROR",
            "message": "An unexpected error occurred. Please try again.",
            "details": {},
            "timestamp": datetime.utcnow().isoformat() + "Z"
        }
    )


# Register routers
app.include_router(health.router)
app.include_router(chat.router)


@app.get("/", include_in_schema=False)
async def root() -> dict:
    """Root endpoint redirect to API documentation.

    Returns:
        dict: Welcome message with links to documentation
    """
    return {
        "message": "RAG Chatbot API",
        "version": settings.api_version,
        "docs": "/docs",
        "health": "/v1/health"
    }


# Startup event
@app.on_event("startup")
async def startup_event() -> None:
    """Execute startup tasks."""
    logger.info(f"Starting RAG Chatbot API v{settings.api_version}")
    logger.info(f"Environment: {settings.environment}")
    logger.info(f"CORS origins: {settings.cors_origins_list}")


# Shutdown event
@app.on_event("shutdown")
async def shutdown_event() -> None:
    """Execute shutdown tasks."""
    logger.info("Shutting down RAG Chatbot API")
