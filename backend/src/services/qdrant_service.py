"""Qdrant vector database service for document retrieval.

This module provides vector search functionality using Qdrant Cloud.
"""

from typing import List, Optional
from qdrant_client import QdrantClient
from qdrant_client.models import Distance, VectorParams, PointStruct, SearchRequest

from src.core.config import settings
from src.core.exceptions import VectorSearchError
from src.models.document import DocumentChunk


class QdrantService:
    """Service for interacting with Qdrant vector database.

    Attributes:
        client: Qdrant client instance
        collection_name: Name of the Qdrant collection
    """

    def __init__(self) -> None:
        """Initialize Qdrant service with client connection."""
        try:
            self.client = QdrantClient(
                url=settings.qdrant_url,
                api_key=settings.qdrant_api_key,
                timeout=10.0
            )
            self.collection_name = settings.qdrant_collection_name
        except Exception as e:
            raise VectorSearchError(f"Failed to initialize Qdrant client: {str(e)}")

    async def search_similar_chunks(
        self,
        query_embedding: List[float],
        top_k: int = 5,
        score_threshold: float = 0.7
    ) -> List[DocumentChunk]:
        """Search for similar document chunks using vector similarity.

        Args:
            query_embedding: Query vector embedding
            top_k: Number of results to return
            score_threshold: Minimum similarity score threshold

        Returns:
            List of DocumentChunk objects with relevance scores

        Raises:
            VectorSearchError: If search fails or embedding dimension is invalid
        """
        # Validate embedding dimension
        if len(query_embedding) != settings.qdrant_vector_size:
            raise VectorSearchError(
                f"Invalid embedding dimension: expected {settings.qdrant_vector_size}, "
                f"got {len(query_embedding)}"
            )

        try:
            # Perform vector search
            search_results = self.client.search(
                collection_name=self.collection_name,
                query_vector=query_embedding,
                limit=top_k,
                score_threshold=score_threshold
            )

            # Convert results to DocumentChunk objects
            chunks = []
            for result in search_results:
                chunk = DocumentChunk(
                    chunk_id=str(result.id),
                    content=result.payload.get("content", ""),
                    chapter_name=result.payload.get("chapter_name", ""),
                    section_title=result.payload.get("section_title", ""),
                    page_url=result.payload.get("page_url", ""),
                    token_count=result.payload.get("token_count", 0),
                    relevance_score=result.score
                )
                chunks.append(chunk)

            return chunks

        except Exception as e:
            raise VectorSearchError(f"Vector search failed: {str(e)}")

    async def store_chunks(self, chunks: List[DocumentChunk]) -> bool:
        """Store document chunks with embeddings in Qdrant.

        Args:
            chunks: List of DocumentChunk objects with embeddings

        Returns:
            True if storage successful

        Raises:
            VectorSearchError: If storage fails
        """
        try:
            # Convert chunks to Qdrant points
            points = []
            for chunk in chunks:
                if chunk.embedding is None:
                    raise VectorSearchError(f"Chunk {chunk.chunk_id} missing embedding")

                point = PointStruct(
                    id=chunk.chunk_id,
                    vector=chunk.embedding,
                    payload={
                        "content": chunk.content,
                        "chapter_name": chunk.chapter_name,
                        "section_title": chunk.section_title,
                        "page_url": chunk.page_url,
                        "token_count": chunk.token_count
                    }
                )
                points.append(point)

            # Upsert points to collection
            self.client.upsert(
                collection_name=self.collection_name,
                points=points
            )

            return True

        except Exception as e:
            raise VectorSearchError(f"Failed to store chunks: {str(e)}")

    async def create_collection(self) -> bool:
        """Create Qdrant collection if it doesn't exist.

        Returns:
            True if collection created or already exists

        Raises:
            VectorSearchError: If collection creation fails
        """
        try:
            # Check if collection exists
            collections = self.client.get_collections().collections
            collection_names = [col.name for col in collections]

            if self.collection_name not in collection_names:
                # Create collection
                self.client.create_collection(
                    collection_name=self.collection_name,
                    vectors_config=VectorParams(
                        size=settings.qdrant_vector_size,
                        distance=Distance.COSINE
                    )
                )

            return True

        except Exception as e:
            raise VectorSearchError(f"Failed to create collection: {str(e)}")
