"""Unit tests for OpenAIService.

Tests the OpenAI integration for embeddings and response generation.
"""

import pytest
from unittest.mock import AsyncMock, Mock, patch
from typing import List

from src.services.openai_service import OpenAIService
from src.core.exceptions import LLMError


@pytest.mark.asyncio
async def test_generate_embedding_success():
    """Test successful embedding generation."""
    # Arrange
    service = OpenAIService()
    text = "What is ROS 2?"
    expected_embedding = [0.1] * 1536

    # Mock OpenAI client
    with patch.object(service, 'client') as mock_client:
        mock_client.embeddings.create = AsyncMock(return_value=Mock(
            data=[Mock(embedding=expected_embedding)]
        ))

        # Act
        result = await service.generate_embedding(text)

        # Assert
        assert len(result) == 1536
        assert result == expected_embedding
        mock_client.embeddings.create.assert_called_once_with(
            model="text-embedding-ada-002",
            input=text
        )


@pytest.mark.asyncio
async def test_generate_embedding_empty_text():
    """Test embedding generation rejects empty text."""
    # Arrange
    service = OpenAIService()
    empty_text = ""

    # Act & Assert
    with pytest.raises(LLMError) as exc_info:
        await service.generate_embedding(empty_text)

    assert "empty" in str(exc_info.value).lower()


@pytest.mark.asyncio
async def test_generate_embedding_openai_error():
    """Test embedding generation handles OpenAI API errors."""
    # Arrange
    service = OpenAIService()
    text = "What is ROS 2?"

    # Mock OpenAI client raising exception
    with patch.object(service, 'client') as mock_client:
        mock_client.embeddings.create = AsyncMock(
            side_effect=Exception("OpenAI API rate limit exceeded")
        )

        # Act & Assert
        with pytest.raises(LLMError) as exc_info:
            await service.generate_embedding(text)

        assert "rate limit" in str(exc_info.value).lower()


@pytest.mark.asyncio
async def test_generate_embedding_text_too_long():
    """Test embedding generation handles text exceeding token limit."""
    # Arrange
    service = OpenAIService()
    # Create text that exceeds 8191 tokens (ada-002 limit)
    long_text = "word " * 10000

    # Mock OpenAI client raising token limit error
    with patch.object(service, 'client') as mock_client:
        mock_client.embeddings.create = AsyncMock(
            side_effect=Exception("Token limit exceeded")
        )

        # Act & Assert
        with pytest.raises(LLMError) as exc_info:
            await service.generate_embedding(long_text)

        assert "token" in str(exc_info.value).lower()


@pytest.mark.asyncio
async def test_generate_response_success():
    """Test successful response generation with context."""
    # Arrange
    service = OpenAIService()
    question = "What is ROS 2?"
    context_chunks = [
        "ROS 2 is a set of software libraries and tools for building robot applications.",
        "It provides hardware abstraction, device drivers, and communication between processes."
    ]
    expected_response = "ROS 2 is a set of software libraries and tools for building robot applications. It provides hardware abstraction, device drivers, and communication between processes."

    # Mock OpenAI client
    with patch.object(service, 'client') as mock_client:
        mock_client.chat.completions.create = AsyncMock(return_value=Mock(
            choices=[Mock(message=Mock(content=expected_response))]
        ))

        # Act
        result = await service.generate_response(
            question=question,
            context_chunks=context_chunks,
            language="en"
        )

        # Assert
        assert result == expected_response
        mock_client.chat.completions.create.assert_called_once()
        call_args = mock_client.chat.completions.create.call_args
        assert call_args.kwargs['model'] == "gpt-4"
        assert len(call_args.kwargs['messages']) >= 2  # System + user message


@pytest.mark.asyncio
async def test_generate_response_no_context():
    """Test response generation without context chunks."""
    # Arrange
    service = OpenAIService()
    question = "What is ROS 2?"
    context_chunks = []
    expected_response = "I don't have enough information to answer that question based on the textbook content."

    # Mock OpenAI client
    with patch.object(service, 'client') as mock_client:
        mock_client.chat.completions.create = AsyncMock(return_value=Mock(
            choices=[Mock(message=Mock(content=expected_response))]
        ))

        # Act
        result = await service.generate_response(
            question=question,
            context_chunks=context_chunks,
            language="en"
        )

        # Assert
        assert "don't have enough information" in result.lower()


@pytest.mark.asyncio
async def test_generate_response_with_selected_text():
    """Test response generation with selected text (no RAG)."""
    # Arrange
    service = OpenAIService()
    question = "Explain this in simpler terms"
    selected_text = "URDF (Unified Robot Description Format) is an XML format for representing a robot model."
    expected_response = "URDF is a way to describe what a robot looks like using a special file format called XML."

    # Mock OpenAI client
    with patch.object(service, 'client') as mock_client:
        mock_client.chat.completions.create = AsyncMock(return_value=Mock(
            choices=[Mock(message=Mock(content=expected_response))]
        ))

        # Act
        result = await service.generate_response(
            question=question,
            context_chunks=[],
            language="en",
            selected_text=selected_text
        )

        # Assert
        assert "simpler" in result.lower() or "URDF" in result
        call_args = mock_client.chat.completions.create.call_args
        # Verify selected_text was included in the prompt
        messages = call_args.kwargs['messages']
        assert any(selected_text in str(msg) for msg in messages)


@pytest.mark.asyncio
async def test_generate_response_urdu_language():
    """Test response generation in Urdu language."""
    # Arrange
    service = OpenAIService()
    question = "ROS 2 کیا ہے؟"
    context_chunks = ["ROS 2 is a set of software libraries..."]
    expected_response = "ROS 2 سافٹ ویئر لائبریریوں اور ٹولز کا ایک سیٹ ہے"

    # Mock OpenAI client
    with patch.object(service, 'client') as mock_client:
        mock_client.chat.completions.create = AsyncMock(return_value=Mock(
            choices=[Mock(message=Mock(content=expected_response))]
        ))

        # Act
        result = await service.generate_response(
            question=question,
            context_chunks=context_chunks,
            language="ur"
        )

        # Assert
        assert result == expected_response
        call_args = mock_client.chat.completions.create.call_args
        # Verify language instruction was included
        messages = call_args.kwargs['messages']
        assert any("Urdu" in str(msg) or "اردو" in str(msg) for msg in messages)


@pytest.mark.asyncio
async def test_generate_response_openai_error():
    """Test response generation handles OpenAI API errors."""
    # Arrange
    service = OpenAIService()
    question = "What is ROS 2?"
    context_chunks = ["ROS 2 is a set of software libraries..."]

    # Mock OpenAI client raising exception
    with patch.object(service, 'client') as mock_client:
        mock_client.chat.completions.create = AsyncMock(
            side_effect=Exception("OpenAI API error")
        )

        # Act & Assert
        with pytest.raises(LLMError) as exc_info:
            await service.generate_response(
                question=question,
                context_chunks=context_chunks,
                language="en"
            )

        assert "OpenAI API error" in str(exc_info.value)


@pytest.mark.asyncio
async def test_generate_response_empty_question():
    """Test response generation rejects empty question."""
    # Arrange
    service = OpenAIService()
    empty_question = ""
    context_chunks = ["Some context"]

    # Act & Assert
    with pytest.raises(LLMError) as exc_info:
        await service.generate_response(
            question=empty_question,
            context_chunks=context_chunks,
            language="en"
        )

    assert "empty" in str(exc_info.value).lower()


@pytest.mark.asyncio
async def test_generate_response_temperature_control():
    """Test response generation uses correct temperature setting."""
    # Arrange
    service = OpenAIService()
    question = "What is ROS 2?"
    context_chunks = ["ROS 2 is a set of software libraries..."]

    # Mock OpenAI client
    with patch.object(service, 'client') as mock_client:
        mock_client.chat.completions.create = AsyncMock(return_value=Mock(
            choices=[Mock(message=Mock(content="Response"))]
        ))

        # Act
        await service.generate_response(
            question=question,
            context_chunks=context_chunks,
            language="en"
        )

        # Assert
        call_args = mock_client.chat.completions.create.call_args
        # Temperature should be low for factual responses (0.3 or similar)
        assert call_args.kwargs['temperature'] <= 0.5
