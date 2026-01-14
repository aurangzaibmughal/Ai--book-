"""Integration tests for chat endpoints.

Tests the complete flow of chat requests through the API.
"""

import pytest
from httpx import AsyncClient
from unittest.mock import patch, AsyncMock, Mock
from uuid import uuid4

from src.main import app


@pytest.mark.asyncio
async def test_chat_endpoint_new_session(client: AsyncClient):
    """Test POST /chat endpoint creates new session and returns response.

    This test covers T023: Integration test for POST /chat endpoint (new session).
    """
    # Arrange
    request_payload = {
        "session_id": None,
        "question": "What is ROS 2?",
        "selected_text": None,
        "language": "en"
    }

    expected_session_id = str(uuid4())
    expected_message_id = str(uuid4())

    # Mock services
    with patch('src.api.routers.chat.openai_service') as mock_openai, \
         patch('src.api.routers.chat.qdrant_service') as mock_qdrant, \
         patch('src.api.routers.chat.neon_service') as mock_neon:

        # Setup mocks
        mock_openai.generate_embedding = AsyncMock(return_value=[0.1] * 1536)
        mock_openai.generate_response = AsyncMock(
            return_value="ROS 2 is a set of software libraries and tools for building robot applications."
        )

        mock_qdrant.search_similar_chunks = AsyncMock(return_value=[
            Mock(
                chunk_id="chunk-1",
                content="ROS 2 is a set of software libraries...",
                chapter_name="Chapter 2: ROS 2 Architecture",
                section_title="Introduction to ROS 2",
                page_url="https://example.com/chapter-02",
                relevance_score=0.89
            )
        ])

        mock_neon.create_session = AsyncMock(return_value=expected_session_id)
        mock_neon.create_message = AsyncMock(return_value=expected_message_id)

        # Act
        response = await client.post("/v1/chat", json=request_payload)

        # Assert
        assert response.status_code == 200
        data = response.json()
        assert data["session_id"] == expected_session_id
        assert data["message_id"] == expected_message_id
        assert "ROS 2" in data["answer"]
        assert len(data["sources"]) > 0
        assert data["sources"][0]["chapter_name"] == "Chapter 2: ROS 2 Architecture"
        assert data["mode"] == "full_book"
        assert data["processing_time_ms"] > 0

        # Verify service calls
        mock_openai.generate_embedding.assert_called_once()
        mock_qdrant.search_similar_chunks.assert_called_once()
        mock_openai.generate_response.assert_called_once()
        mock_neon.create_session.assert_called_once()
        assert mock_neon.create_message.call_count == 2  # User message + assistant message


@pytest.mark.asyncio
async def test_chat_endpoint_existing_session(client: AsyncClient):
    """Test POST /chat endpoint with existing session continues conversation.

    This test covers T024: Integration test for POST /chat endpoint (existing session).
    """
    # Arrange
    existing_session_id = str(uuid4())
    request_payload = {
        "session_id": existing_session_id,
        "question": "Tell me more about ROS 2 nodes",
        "selected_text": None,
        "language": "en"
    }

    expected_message_id = str(uuid4())

    # Mock services
    with patch('src.api.routers.chat.openai_service') as mock_openai, \
         patch('src.api.routers.chat.qdrant_service') as mock_qdrant, \
         patch('src.api.routers.chat.neon_service') as mock_neon:

        # Setup mocks
        mock_openai.generate_embedding = AsyncMock(return_value=[0.1] * 1536)
        mock_openai.generate_response = AsyncMock(
            return_value="ROS 2 nodes are the fundamental building blocks of a ROS 2 application."
        )

        mock_qdrant.search_similar_chunks = AsyncMock(return_value=[
            Mock(
                chunk_id="chunk-2",
                content="Nodes are the fundamental building blocks...",
                chapter_name="Chapter 2: ROS 2 Architecture",
                section_title="ROS 2 Nodes",
                page_url="https://example.com/chapter-02#nodes",
                relevance_score=0.92
            )
        ])

        mock_neon.get_session = AsyncMock(return_value=Mock(
            id=existing_session_id,
            user_id=None,
            is_active=True
        ))
        mock_neon.create_message = AsyncMock(return_value=expected_message_id)

        # Act
        response = await client.post("/v1/chat", json=request_payload)

        # Assert
        assert response.status_code == 200
        data = response.json()
        assert data["session_id"] == existing_session_id
        assert data["message_id"] == expected_message_id
        assert "nodes" in data["answer"].lower()
        assert len(data["sources"]) > 0
        assert data["mode"] == "full_book"

        # Verify session was retrieved, not created
        mock_neon.get_session.assert_called_once_with(session_id=existing_session_id)
        mock_neon.create_session.assert_not_called()


@pytest.mark.asyncio
async def test_chat_endpoint_no_sources_found(client: AsyncClient):
    """Test POST /chat endpoint when no relevant sources are found.

    This test covers T025: Integration test for POST /chat endpoint (no sources found).
    """
    # Arrange
    request_payload = {
        "session_id": None,
        "question": "What is quantum computing?",
        "selected_text": None,
        "language": "en"
    }

    expected_session_id = str(uuid4())
    expected_message_id = str(uuid4())

    # Mock services
    with patch('src.api.routers.chat.openai_service') as mock_openai, \
         patch('src.api.routers.chat.qdrant_service') as mock_qdrant, \
         patch('src.api.routers.chat.neon_service') as mock_neon:

        # Setup mocks - no sources found
        mock_openai.generate_embedding = AsyncMock(return_value=[0.1] * 1536)
        mock_qdrant.search_similar_chunks = AsyncMock(return_value=[])  # Empty results
        mock_openai.generate_response = AsyncMock(
            return_value="I couldn't find information about this topic in the textbook."
        )

        mock_neon.create_session = AsyncMock(return_value=expected_session_id)
        mock_neon.create_message = AsyncMock(return_value=expected_message_id)

        # Act
        response = await client.post("/v1/chat", json=request_payload)

        # Assert
        assert response.status_code == 200
        data = response.json()
        assert data["session_id"] == expected_session_id
        assert "couldn't find information" in data["answer"].lower()
        assert len(data["sources"]) == 0
        assert data["mode"] == "full_book"

        # Verify services were called correctly
        mock_qdrant.search_similar_chunks.assert_called_once()
        mock_openai.generate_response.assert_called_once()


@pytest.mark.asyncio
async def test_chat_endpoint_validation_error_empty_question(client: AsyncClient):
    """Test POST /chat endpoint rejects empty question."""
    # Arrange
    request_payload = {
        "session_id": None,
        "question": "",  # Empty question
        "selected_text": None,
        "language": "en"
    }

    # Act
    response = await client.post("/v1/chat", json=request_payload)

    # Assert
    assert response.status_code == 422  # Validation error
    data = response.json()
    assert "detail" in data


@pytest.mark.asyncio
async def test_chat_endpoint_validation_error_question_too_long(client: AsyncClient):
    """Test POST /chat endpoint rejects question exceeding length limit."""
    # Arrange
    request_payload = {
        "session_id": None,
        "question": "x" * 1001,  # Exceeds 1000 character limit
        "selected_text": None,
        "language": "en"
    }

    # Act
    response = await client.post("/v1/chat", json=request_payload)

    # Assert
    assert response.status_code == 422  # Validation error
    data = response.json()
    assert "detail" in data


@pytest.mark.asyncio
async def test_chat_endpoint_selected_text_mode(client: AsyncClient):
    """Test POST /chat endpoint with selected text (context-based mode)."""
    # Arrange
    request_payload = {
        "session_id": None,
        "question": "Explain this in simpler terms",
        "selected_text": "URDF (Unified Robot Description Format) is an XML format for representing a robot model.",
        "language": "en"
    }

    expected_session_id = str(uuid4())
    expected_message_id = str(uuid4())

    # Mock services
    with patch('src.api.routers.chat.openai_service') as mock_openai, \
         patch('src.api.routers.chat.qdrant_service') as mock_qdrant, \
         patch('src.api.routers.chat.neon_service') as mock_neon:

        # Setup mocks - no vector search for selected text mode
        mock_openai.generate_response = AsyncMock(
            return_value="URDF is a way to describe what a robot looks like using a special file format called XML."
        )

        mock_neon.create_session = AsyncMock(return_value=expected_session_id)
        mock_neon.create_message = AsyncMock(return_value=expected_message_id)

        # Act
        response = await client.post("/v1/chat", json=request_payload)

        # Assert
        assert response.status_code == 200
        data = response.json()
        assert data["mode"] == "selected_text"
        assert "URDF" in data["answer"]
        assert len(data["sources"]) == 0  # No sources in selected text mode

        # Verify vector search was NOT called
        mock_qdrant.search_similar_chunks.assert_not_called()
        mock_openai.generate_embedding.assert_not_called()


@pytest.mark.asyncio
async def test_chat_endpoint_service_error_handling(client: AsyncClient):
    """Test POST /chat endpoint handles service errors gracefully."""
    # Arrange
    request_payload = {
        "session_id": None,
        "question": "What is ROS 2?",
        "selected_text": None,
        "language": "en"
    }

    # Mock services with error
    with patch('src.api.routers.chat.openai_service') as mock_openai:
        mock_openai.generate_embedding = AsyncMock(
            side_effect=Exception("OpenAI API rate limit exceeded")
        )

        # Act
        response = await client.post("/v1/chat", json=request_payload)

        # Assert
        assert response.status_code in [500, 503]  # Internal server error or service unavailable
        data = response.json()
        assert "error" in data or "detail" in data


@pytest.mark.asyncio
async def test_health_endpoint(client: AsyncClient):
    """Test GET /health endpoint returns service status.

    This test covers T026: Integration test for GET /health endpoint.
    """
    # Act
    response = await client.get("/health")

    # Assert
    assert response.status_code == 200
    data = response.json()
    assert data["status"] == "healthy"
    assert "timestamp" in data
    assert "services" in data

    # Verify service checks
    services = data["services"]
    assert "database" in services
    assert "vector_store" in services
    assert "llm" in services


@pytest.mark.asyncio
async def test_health_endpoint_service_degraded(client: AsyncClient):
    """Test GET /health endpoint when services are degraded."""
    # Mock service health checks
    with patch('src.api.routers.health.check_database_health') as mock_db, \
         patch('src.api.routers.health.check_qdrant_health') as mock_qdrant, \
         patch('src.api.routers.health.check_openai_health') as mock_openai:

        # Setup mocks - database is down
        mock_db.return_value = {"status": "unhealthy", "error": "Connection timeout"}
        mock_qdrant.return_value = {"status": "healthy"}
        mock_openai.return_value = {"status": "healthy"}

        # Act
        response = await client.get("/health")

        # Assert
        assert response.status_code == 503  # Service unavailable
        data = response.json()
        assert data["status"] == "degraded"
        assert data["services"]["database"]["status"] == "unhealthy"


@pytest.mark.asyncio
async def test_chat_endpoint_rate_limiting(client: AsyncClient):
    """Test POST /chat endpoint enforces rate limiting."""
    # Arrange
    request_payload = {
        "session_id": None,
        "question": "What is ROS 2?",
        "selected_text": None,
        "language": "en"
    }

    # Mock services
    with patch('src.api.routers.chat.openai_service') as mock_openai, \
         patch('src.api.routers.chat.qdrant_service') as mock_qdrant, \
         patch('src.api.routers.chat.neon_service') as mock_neon:

        mock_openai.generate_embedding = AsyncMock(return_value=[0.1] * 1536)
        mock_openai.generate_response = AsyncMock(return_value="Response")
        mock_qdrant.search_similar_chunks = AsyncMock(return_value=[])
        mock_neon.create_session = AsyncMock(return_value=str(uuid4()))
        mock_neon.create_message = AsyncMock(return_value=str(uuid4()))

        # Act - send 61 requests rapidly (rate limit is 60 req/min)
        responses = []
        for _ in range(61):
            response = await client.post("/v1/chat", json=request_payload)
            responses.append(response)

        # Assert - at least one request should be rate limited
        status_codes = [r.status_code for r in responses]
        assert 429 in status_codes  # Too Many Requests


@pytest.mark.asyncio
async def test_chat_endpoint_cors_headers(client: AsyncClient):
    """Test POST /chat endpoint includes CORS headers."""
    # Arrange
    request_payload = {
        "session_id": None,
        "question": "What is ROS 2?",
        "selected_text": None,
        "language": "en"
    }

    # Mock services
    with patch('src.api.routers.chat.openai_service') as mock_openai, \
         patch('src.api.routers.chat.qdrant_service') as mock_qdrant, \
         patch('src.api.routers.chat.neon_service') as mock_neon:

        mock_openai.generate_embedding = AsyncMock(return_value=[0.1] * 1536)
        mock_openai.generate_response = AsyncMock(return_value="Response")
        mock_qdrant.search_similar_chunks = AsyncMock(return_value=[])
        mock_neon.create_session = AsyncMock(return_value=str(uuid4()))
        mock_neon.create_message = AsyncMock(return_value=str(uuid4()))

        # Act
        response = await client.post(
            "/v1/chat",
            json=request_payload,
            headers={"Origin": "https://example.vercel.app"}
        )

        # Assert
        assert response.status_code == 200
        assert "access-control-allow-origin" in response.headers
