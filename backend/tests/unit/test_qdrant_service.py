"""Unit tests for QdrantService.

Tests the vector search functionality for document retrieval.
"""

import pytest
from unittest.mock import AsyncMock, Mock, patch
from typing import List

from src.services.qdrant_service import QdrantService
from src.models.document import DocumentChunk, SourceCitation
from src.core.exceptions import VectorSearchError


@pytest.mark.asyncio
async def test_search_similar_chunks_success():
    """Test successful vector search returns relevant chunks."""
    # Arrange
    service = QdrantService()
    query_embedding = [0.1] * 1536
    expected_chunks = [
        DocumentChunk(
            chunk_id="chunk-1",
            content="ROS 2 is a set of software libraries and tools...",
            chapter_name="Chapter 2: ROS 2 Architecture",
            section_title="Introduction to ROS 2",
            page_url="https://example.com/chapter-02",
            embedding=query_embedding,
            token_count=50
        )
    ]

    # Mock Qdrant client search
    with patch.object(service, 'client') as mock_client:
        mock_client.search = AsyncMock(return_value=[
            Mock(
                id="chunk-1",
                payload={
                    "content": "ROS 2 is a set of software libraries and tools...",
                    "chapter_name": "Chapter 2: ROS 2 Architecture",
                    "section_title": "Introduction to ROS 2",
                    "page_url": "https://example.com/chapter-02",
                    "token_count": 50
                },
                score=0.89
            )
        ])

        # Act
        results = await service.search_similar_chunks(
            query_embedding=query_embedding,
            top_k=5,
            score_threshold=0.7
        )

        # Assert
        assert len(results) == 1
        assert results[0].chunk_id == "chunk-1"
        assert results[0].chapter_name == "Chapter 2: ROS 2 Architecture"
        assert results[0].content.startswith("ROS 2 is a set")
        mock_client.search.assert_called_once()


@pytest.mark.asyncio
async def test_search_similar_chunks_no_results():
    """Test vector search with no results above threshold."""
    # Arrange
    service = QdrantService()
    query_embedding = [0.1] * 1536

    # Mock Qdrant client search returning empty results
    with patch.object(service, 'client') as mock_client:
        mock_client.search = AsyncMock(return_value=[])

        # Act
        results = await service.search_similar_chunks(
            query_embedding=query_embedding,
            top_k=5,
            score_threshold=0.7
        )

        # Assert
        assert len(results) == 0
        mock_client.search.assert_called_once()


@pytest.mark.asyncio
async def test_search_similar_chunks_qdrant_error():
    """Test vector search handles Qdrant connection errors."""
    # Arrange
    service = QdrantService()
    query_embedding = [0.1] * 1536

    # Mock Qdrant client search raising exception
    with patch.object(service, 'client') as mock_client:
        mock_client.search = AsyncMock(side_effect=Exception("Qdrant connection failed"))

        # Act & Assert
        with pytest.raises(VectorSearchError) as exc_info:
            await service.search_similar_chunks(
                query_embedding=query_embedding,
                top_k=5,
                score_threshold=0.7
            )

        assert "Qdrant connection failed" in str(exc_info.value)


@pytest.mark.asyncio
async def test_search_similar_chunks_invalid_embedding_dimension():
    """Test vector search rejects invalid embedding dimensions."""
    # Arrange
    service = QdrantService()
    invalid_embedding = [0.1] * 512  # Wrong dimension (should be 1536)

    # Act & Assert
    with pytest.raises(VectorSearchError) as exc_info:
        await service.search_similar_chunks(
            query_embedding=invalid_embedding,
            top_k=5,
            score_threshold=0.7
        )

    assert "dimension" in str(exc_info.value).lower()


@pytest.mark.asyncio
async def test_store_chunks_success():
    """Test successful storage of document chunks."""
    # Arrange
    service = QdrantService()
    chunks = [
        DocumentChunk(
            chunk_id="chunk-1",
            content="ROS 2 is a set of software libraries...",
            chapter_name="Chapter 2: ROS 2 Architecture",
            section_title="Introduction to ROS 2",
            page_url="https://example.com/chapter-02",
            embedding=[0.1] * 1536,
            token_count=50
        )
    ]

    # Mock Qdrant client upsert
    with patch.object(service, 'client') as mock_client:
        mock_client.upsert = AsyncMock(return_value=Mock(status="completed"))

        # Act
        result = await service.store_chunks(chunks)

        # Assert
        assert result is True
        mock_client.upsert.assert_called_once()


@pytest.mark.asyncio
async def test_store_chunks_qdrant_error():
    """Test chunk storage handles Qdrant errors."""
    # Arrange
    service = QdrantService()
    chunks = [
        DocumentChunk(
            chunk_id="chunk-1",
            content="Test content",
            chapter_name="Chapter 1",
            section_title="Section 1",
            page_url="https://example.com/chapter-01",
            embedding=[0.1] * 1536,
            token_count=10
        )
    ]

    # Mock Qdrant client upsert raising exception
    with patch.object(service, 'client') as mock_client:
        mock_client.upsert = AsyncMock(side_effect=Exception("Storage failed"))

        # Act & Assert
        with pytest.raises(VectorSearchError) as exc_info:
            await service.store_chunks(chunks)

        assert "Storage failed" in str(exc_info.value)
