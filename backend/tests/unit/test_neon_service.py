"""Unit tests for NeonService.

Tests the Neon Postgres database operations for chat sessions and messages.
"""

import pytest
from unittest.mock import AsyncMock, Mock, patch
from datetime import datetime
from uuid import uuid4

from src.services.neon_service import NeonService
from src.models.chat import ChatSession, ChatMessage
from src.core.exceptions import DatabaseError


@pytest.mark.asyncio
async def test_create_session_success():
    """Test successful creation of a new chat session."""
    # Arrange
    service = NeonService()
    user_id = uuid4()
    expected_session_id = uuid4()

    # Mock database session
    mock_session = AsyncMock()
    mock_result = Mock()
    mock_result.scalar_one = Mock(return_value=expected_session_id)
    mock_session.execute = AsyncMock(return_value=mock_result)
    mock_session.commit = AsyncMock()
    mock_session.refresh = AsyncMock()

    # Mock async context manager
    mock_session_maker = AsyncMock()
    mock_session_maker.return_value.__aenter__.return_value = mock_session

    with patch.object(service, 'async_session', mock_session_maker):
        # Act
        result = await service.create_session(user_id=user_id)

        # Assert
        assert result == expected_session_id
        mock_session.execute.assert_called_once()
        mock_session.commit.assert_called_once()


@pytest.mark.asyncio
async def test_create_session_anonymous_user():
    """Test creation of session for anonymous user (no user_id)."""
    # Arrange
    service = NeonService()
    expected_session_id = uuid4()

    # Mock database session
    mock_session = AsyncMock()
    mock_result = Mock()
    mock_result.scalar_one = Mock(return_value=expected_session_id)
    mock_session.execute = AsyncMock(return_value=mock_result)
    mock_session.commit = AsyncMock()
    mock_session.refresh = AsyncMock()

    # Mock async context manager
    mock_session_maker = AsyncMock()
    mock_session_maker.return_value.__aenter__.return_value = mock_session

    with patch.object(service, 'async_session', mock_session_maker):
        # Act
        result = await service.create_session(user_id=None)

        # Assert
        assert result == expected_session_id
        mock_session.execute.assert_called_once()
        mock_session.commit.assert_called_once()


@pytest.mark.asyncio
async def test_create_session_database_error():
    """Test session creation handles database errors."""
    # Arrange
    service = NeonService()
    user_id = uuid4()

    # Mock database session raising exception
    mock_session = AsyncMock()
    mock_session.execute = AsyncMock(side_effect=Exception("Database connection failed"))

    # Mock async context manager
    mock_session_maker = AsyncMock()
    mock_session_maker.return_value.__aenter__.return_value = mock_session

    with patch.object(service, 'async_session', mock_session_maker):
        # Act & Assert
        with pytest.raises(DatabaseError) as exc_info:
            await service.create_session(user_id=user_id)

        assert "Database connection failed" in str(exc_info.value)


@pytest.mark.asyncio
async def test_get_session_success():
    """Test successful retrieval of existing session."""
    # Arrange
    service = NeonService()
    session_id = uuid4()
    user_id = uuid4()
    expected_session = ChatSession(
        id=session_id,
        user_id=user_id,
        created_at=datetime.utcnow(),
        updated_at=datetime.utcnow(),
        is_active=True,
        metadata={}
    )

    # Mock database session
    with patch.object(service, 'session') as mock_session:
        mock_result = Mock()
        mock_result.scalar_one_or_none = Mock(return_value=expected_session)
        mock_session.execute = AsyncMock(return_value=mock_result)

        # Act
        result = await service.get_session(session_id=session_id)

        # Assert
        assert result is not None
        assert result.id == session_id
        assert result.user_id == user_id
        assert result.is_active is True
        mock_session.execute.assert_called_once()


@pytest.mark.asyncio
async def test_get_session_not_found():
    """Test retrieval of non-existent session returns None."""
    # Arrange
    service = NeonService()
    session_id = uuid4()

    # Mock database session returning None
    with patch.object(service, 'session') as mock_session:
        mock_result = Mock()
        mock_result.scalar_one_or_none = Mock(return_value=None)
        mock_session.execute = AsyncMock(return_value=mock_result)

        # Act
        result = await service.get_session(session_id=session_id)

        # Assert
        assert result is None
        mock_session.execute.assert_called_once()


@pytest.mark.asyncio
async def test_get_session_database_error():
    """Test session retrieval handles database errors."""
    # Arrange
    service = NeonService()
    session_id = uuid4()

    # Mock database session raising exception
    with patch.object(service, 'session') as mock_session:
        mock_session.execute = AsyncMock(side_effect=Exception("Query failed"))

        # Act & Assert
        with pytest.raises(DatabaseError) as exc_info:
            await service.get_session(session_id=session_id)

        assert "Query failed" in str(exc_info.value)


@pytest.mark.asyncio
async def test_create_message_success():
    """Test successful creation of a chat message."""
    # Arrange
    service = NeonService()
    session_id = uuid4()
    expected_message_id = uuid4()
    message_data = {
        "role": "user",
        "content": "What is ROS 2?",
        "mode": "full_book",
        "selected_text": None,
        "sources": None
    }

    # Mock database session
    with patch.object(service, 'session') as mock_session:
        mock_result = Mock()
        mock_result.scalar_one = Mock(return_value=expected_message_id)
        mock_session.execute = AsyncMock(return_value=mock_result)
        mock_session.commit = AsyncMock()

        # Act
        result = await service.create_message(
            session_id=session_id,
            role=message_data["role"],
            content=message_data["content"],
            mode=message_data["mode"],
            selected_text=message_data["selected_text"],
            sources=message_data["sources"]
        )

        # Assert
        assert result == expected_message_id
        mock_session.execute.assert_called_once()
        mock_session.commit.assert_called_once()


@pytest.mark.asyncio
async def test_create_message_with_sources():
    """Test creation of assistant message with source citations."""
    # Arrange
    service = NeonService()
    session_id = uuid4()
    expected_message_id = uuid4()
    sources = [
        {
            "chunk_id": "chunk-1",
            "chapter_name": "Chapter 2: ROS 2 Architecture",
            "section_title": "Introduction to ROS 2",
            "page_url": "https://example.com/chapter-02",
            "relevance_score": 0.89,
            "excerpt": "ROS 2 is a set of software libraries..."
        }
    ]

    # Mock database session
    with patch.object(service, 'session') as mock_session:
        mock_result = Mock()
        mock_result.scalar_one = Mock(return_value=expected_message_id)
        mock_session.execute = AsyncMock(return_value=mock_result)
        mock_session.commit = AsyncMock()

        # Act
        result = await service.create_message(
            session_id=session_id,
            role="assistant",
            content="ROS 2 is a set of software libraries and tools...",
            mode="full_book",
            selected_text=None,
            sources=sources
        )

        # Assert
        assert result == expected_message_id
        mock_session.execute.assert_called_once()
        mock_session.commit.assert_called_once()


@pytest.mark.asyncio
async def test_create_message_selected_text_mode():
    """Test creation of message in selected-text mode."""
    # Arrange
    service = NeonService()
    session_id = uuid4()
    expected_message_id = uuid4()
    selected_text = "URDF is an XML format for representing a robot model."

    # Mock database session
    with patch.object(service, 'session') as mock_session:
        mock_result = Mock()
        mock_result.scalar_one = Mock(return_value=expected_message_id)
        mock_session.execute = AsyncMock(return_value=mock_result)
        mock_session.commit = AsyncMock()

        # Act
        result = await service.create_message(
            session_id=session_id,
            role="user",
            content="Explain this in simpler terms",
            mode="selected_text",
            selected_text=selected_text,
            sources=None
        )

        # Assert
        assert result == expected_message_id
        mock_session.execute.assert_called_once()
        mock_session.commit.assert_called_once()


@pytest.mark.asyncio
async def test_create_message_invalid_role():
    """Test message creation rejects invalid role."""
    # Arrange
    service = NeonService()
    session_id = uuid4()

    # Act & Assert
    with pytest.raises(DatabaseError) as exc_info:
        await service.create_message(
            session_id=session_id,
            role="invalid_role",  # Should be 'user' or 'assistant'
            content="Test message",
            mode="full_book",
            selected_text=None,
            sources=None
        )

    assert "role" in str(exc_info.value).lower()


@pytest.mark.asyncio
async def test_create_message_content_too_long():
    """Test message creation rejects content exceeding length limit."""
    # Arrange
    service = NeonService()
    session_id = uuid4()
    long_content = "x" * 10001  # Exceeds 10000 character limit

    # Act & Assert
    with pytest.raises(DatabaseError) as exc_info:
        await service.create_message(
            session_id=session_id,
            role="user",
            content=long_content,
            mode="full_book",
            selected_text=None,
            sources=None
        )

    assert "length" in str(exc_info.value).lower()


@pytest.mark.asyncio
async def test_create_message_database_error():
    """Test message creation handles database errors."""
    # Arrange
    service = NeonService()
    session_id = uuid4()

    # Mock database session raising exception
    with patch.object(service, 'session') as mock_session:
        mock_session.execute = AsyncMock(side_effect=Exception("Insert failed"))

        # Act & Assert
        with pytest.raises(DatabaseError) as exc_info:
            await service.create_message(
                session_id=session_id,
                role="user",
                content="What is ROS 2?",
                mode="full_book",
                selected_text=None,
                sources=None
            )

        assert "Insert failed" in str(exc_info.value)


@pytest.mark.asyncio
async def test_get_messages_success():
    """Test successful retrieval of messages for a session."""
    # Arrange
    service = NeonService()
    session_id = uuid4()
    expected_messages = [
        ChatMessage(
            id=uuid4(),
            session_id=session_id,
            role="user",
            content="What is ROS 2?",
            mode="full_book",
            selected_text=None,
            sources=None,
            created_at=datetime.utcnow(),
            metadata={}
        ),
        ChatMessage(
            id=uuid4(),
            session_id=session_id,
            role="assistant",
            content="ROS 2 is a set of software libraries...",
            mode="full_book",
            selected_text=None,
            sources=[],
            created_at=datetime.utcnow(),
            metadata={}
        )
    ]

    # Mock database session
    with patch.object(service, 'session') as mock_session:
        mock_result = Mock()
        mock_result.scalars = Mock(return_value=Mock(all=Mock(return_value=expected_messages)))
        mock_session.execute = AsyncMock(return_value=mock_result)

        # Act
        result = await service.get_messages(session_id=session_id)

        # Assert
        assert len(result) == 2
        assert result[0].role == "user"
        assert result[1].role == "assistant"
        mock_session.execute.assert_called_once()


@pytest.mark.asyncio
async def test_get_messages_empty_session():
    """Test retrieval of messages for session with no messages."""
    # Arrange
    service = NeonService()
    session_id = uuid4()

    # Mock database session returning empty list
    with patch.object(service, 'session') as mock_session:
        mock_result = Mock()
        mock_result.scalars = Mock(return_value=Mock(all=Mock(return_value=[])))
        mock_session.execute = AsyncMock(return_value=mock_result)

        # Act
        result = await service.get_messages(session_id=session_id)

        # Assert
        assert len(result) == 0
        mock_session.execute.assert_called_once()


@pytest.mark.asyncio
async def test_get_messages_database_error():
    """Test message retrieval handles database errors."""
    # Arrange
    service = NeonService()
    session_id = uuid4()

    # Mock database session raising exception
    with patch.object(service, 'session') as mock_session:
        mock_session.execute = AsyncMock(side_effect=Exception("Query failed"))

        # Act & Assert
        with pytest.raises(DatabaseError) as exc_info:
            await service.get_messages(session_id=session_id)

        assert "Query failed" in str(exc_info.value)
