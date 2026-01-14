"""Quick start script to run the backend server locally.

This script starts the FastAPI backend server for local development and testing.
"""

import uvicorn
from src.core.config import settings

if __name__ == "__main__":
    print(f"🚀 Starting RAG Chatbot Backend v{settings.api_version}")
    print(f"📍 Environment: {settings.environment}")
    print(f"🌐 Server: http://{settings.api_host}:{settings.api_port}")
    print(f"📚 API Docs: http://{settings.api_host}:{settings.api_port}/docs")
    print(f"🔧 CORS Origins: {settings.cors_origins_list}")
    print("\n⚠️  Make sure you have set up your .env file with required API keys!\n")

    uvicorn.run(
        "src.main:app",
        host=settings.api_host,
        port=settings.api_port,
        reload=settings.api_reload,
        log_level=settings.log_level.lower()
    )
