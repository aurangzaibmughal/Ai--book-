"""Document models for the RAG chatbot.

This module defines Pydantic models for document chunks and source citations.
"""

from typing import Optional, List
from pydantic import BaseModel, Field


class DocumentChunk(BaseModel):
    """Represents a chunk of textbook content with embedding.

    Attributes:
        chunk_id: Unique chunk identifier
        content: Text content of the chunk
        chapter_name: Name of the chapter this chunk belongs to
        section_title: Section title within the chapter
        page_url: URL to the page containing this content
        embedding: Vector embedding of the content
        token_count: Number of tokens in the chunk
        relevance_score: Relevance score from vector search (optional)
    """

    chunk_id: str
    content: str = Field(..., min_length=1)
    chapter_name: str
    section_title: str
    page_url: str
    embedding: Optional[List[float]] = None
    token_count: int = Field(..., ge=0)
    relevance_score: Optional[float] = Field(None, ge=0.0, le=1.0)

    class Config:
        json_schema_extra = {
            "example": {
                "chunk_id": "chunk-1",
                "content": "ROS 2 is a set of software libraries and tools for building robot applications.",
                "chapter_name": "Chapter 2: ROS 2 Architecture",
                "section_title": "Introduction to ROS 2",
                "page_url": "https://example.com/chapter-02",
                "embedding": [0.1, 0.2, 0.3],
                "token_count": 50,
                "relevance_score": 0.89
            }
        }


class SourceCitation(BaseModel):
    """Represents a source citation for a chat response.

    Attributes:
        chunk_id: ID of the source chunk
        chapter_name: Name of the chapter
        section_title: Section title
        page_url: URL to the page
        relevance_score: Relevance score from vector search
        excerpt: Short excerpt from the source
    """

    chunk_id: str
    chapter_name: str
    section_title: str
    page_url: str
    relevance_score: float = Field(..., ge=0.0, le=1.0)
    excerpt: str = Field(..., max_length=500)

    class Config:
        json_schema_extra = {
            "example": {
                "chunk_id": "chunk-1",
                "chapter_name": "Chapter 2: ROS 2 Architecture",
                "section_title": "Introduction to ROS 2",
                "page_url": "https://example.com/chapter-02",
                "relevance_score": 0.89,
                "excerpt": "ROS 2 is a set of software libraries and tools..."
            }
        }
