"""Pytest configuration and fixtures for the RAG chatbot backend tests.

This module provides test fixtures, mock services, and test database setup.
"""

import os
import pytest
from typing import AsyncGenerator, Generator
from unittest.mock import Mock, AsyncMock
from httpx import AsyncClient
from fastapi import FastAPI

# Set test environment variables before importing app
os.environ["OPENAI_API_KEY"] = "test-openai-key"
os.environ["OPENAI_MODEL"] = "gpt-4"
os.environ["OPENAI_EMBEDDING_MODEL"] = "text-embedding-ada-002"
os.environ["QDRANT_URL"] = "http://test-qdrant:6333"
os.environ["QDRANT_API_KEY"] = "test-qdrant-key"
os.environ["QDRANT_COLLECTION_NAME"] = "test_textbook_chunks"
os.environ["DATABASE_URL"] = "postgresql+asyncpg://test:test@localhost:5432/test_db"
os.environ["ENVIRONMENT"] = "test"
os.environ["LOG_LEVEL"] = "ERROR"

from src.main import app


@pytest.fixture(scope="session")
def anyio_backend() -> str:
    """Configure async backend for pytest-asyncio.

    Returns:
        str: Backend name (asyncio)
    """
    return "asyncio"


@pytest.fixture
async def client() -> AsyncGenerator[AsyncClient, None]:
    """Create async HTTP client for testing FastAPI endpoints.

    Yields:
        AsyncClient: HTTP client for making test requests
    """
    async with AsyncClient(app=app, base_url="http://test") as ac:
        yield ac


@pytest.fixture
def mock_qdrant_service() -> Mock:
    """Create mock QdrantService for testing.

    Returns:
        Mock: Mocked QdrantService instance
    """
    mock = Mock()
    mock.search_similar_chunks = AsyncMock(return_value=[])
    mock.store_chunks = AsyncMock(return_value=True)
    return mock


@pytest.fixture
def mock_openai_service() -> Mock:
    """Create mock OpenAIService for testing.

    Returns:
        Mock: Mocked OpenAIService instance
    """
    mock = Mock()
    mock.generate_embedding = AsyncMock(return_value=[0.1] * 1536)
    mock.generate_response = AsyncMock(
        return_value="This is a test response from the chatbot."
    )
    return mock


@pytest.fixture
def mock_neon_service() -> Mock:
    """Create mock NeonService for testing.

    Returns:
        Mock: Mocked NeonService instance
    """
    mock = Mock()
    mock.create_session = AsyncMock(return_value="test-session-id")
    mock.get_session = AsyncMock(return_value=None)
    mock.create_message = AsyncMock(return_value="test-message-id")
    mock.get_messages = AsyncMock(return_value=[])
    return mock


@pytest.fixture
def sample_chat_request() -> dict:
    """Create sample chat request payload for testing.

    Returns:
        dict: Sample ChatRequest data
    """
    return {
        "session_id": None,
        "question": "What is ROS 2?",
        "selected_text": None,
        "language": "en"
    }


@pytest.fixture
def sample_document_chunks() -> list:
    """Create sample document chunks for testing.

    Returns:
        list: Sample DocumentChunk data
    """
    return [
        {
            "chunk_id": "test-chunk-1",
            "content": "ROS 2 is a set of software libraries and tools...",
            "chapter_name": "Chapter 2: ROS 2 Architecture",
            "section_title": "Introduction to ROS 2",
            "page_url": "https://example.com/chapter-02",
            "relevance_score": 0.89,
            "excerpt": "ROS 2 is a set of software libraries..."
        }
    ]
