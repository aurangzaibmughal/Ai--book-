"""Chat models for the RAG chatbot.

This module defines Pydantic models for chat sessions, messages, requests, and responses.
"""

from typing import Optional, List, Dict, Any
from datetime import datetime
from uuid import UUID, uuid4
from pydantic import BaseModel, Field, field_validator


class ChatMessage(BaseModel):
    """Represents a single message in a chat conversation.

    Attributes:
        id: Unique message identifier
        session_id: ID of the chat session this message belongs to
        role: Message role (user or assistant)
        content: Message text content
        mode: Query mode used (full_book or selected_text)
        selected_text: Text selected by user (if any)
        sources: List of source citations (for assistant messages)
        created_at: Message creation timestamp
        metadata: Additional metadata
    """

    id: UUID = Field(default_factory=uuid4)
    session_id: UUID
    role: str = Field(..., pattern="^(user|assistant)$")
    content: str = Field(..., min_length=1, max_length=10000)
    mode: str = Field(..., pattern="^(full_book|selected_text)$")
    selected_text: Optional[str] = Field(None, max_length=5000)
    sources: Optional[List[Dict[str, Any]]] = None
    created_at: datetime = Field(default_factory=datetime.utcnow)
    metadata: Dict[str, Any] = Field(default_factory=dict)

    class Config:
        json_schema_extra = {
            "example": {
                "id": "123e4567-e89b-12d3-a456-426614174000",
                "session_id": "123e4567-e89b-12d3-a456-426614174001",
                "role": "user",
                "content": "What is ROS 2?",
                "mode": "full_book",
                "selected_text": None,
                "sources": None,
                "created_at": "2026-01-14T12:00:00Z",
                "metadata": {}
            }
        }


class ChatSession(BaseModel):
    """Represents a chat conversation session.

    Attributes:
        id: Unique session identifier
        user_id: ID of the user (None for anonymous)
        created_at: Session creation timestamp
        updated_at: Last activity timestamp
        is_active: Whether session is active
        metadata: Additional metadata
    """

    id: UUID = Field(default_factory=uuid4)
    user_id: Optional[UUID] = None
    created_at: datetime = Field(default_factory=datetime.utcnow)
    updated_at: datetime = Field(default_factory=datetime.utcnow)
    is_active: bool = True
    metadata: Dict[str, Any] = Field(default_factory=dict)

    class Config:
        json_schema_extra = {
            "example": {
                "id": "123e4567-e89b-12d3-a456-426614174000",
                "user_id": None,
                "created_at": "2026-01-14T12:00:00Z",
                "updated_at": "2026-01-14T12:05:00Z",
                "is_active": True,
                "metadata": {}
            }
        }


class ChatRequest(BaseModel):
    """Request model for chat endpoint.

    Attributes:
        session_id: Existing session ID (None for new session)
        question: User's question
        selected_text: Text selected by user (triggers selected_text mode)
        language: Response language (en or ur)
    """

    session_id: Optional[str] = None
    question: str = Field(..., min_length=1, max_length=1000)
    selected_text: Optional[str] = Field(None, max_length=5000)
    language: str = Field(default="en", pattern="^(en|ur)$")

    @field_validator('question')
    @classmethod
    def validate_question(cls, v: str) -> str:
        """Validate question is not empty or whitespace only."""
        if not v or not v.strip():
            raise ValueError("Question cannot be empty or whitespace only")
        return v.strip()

    class Config:
        json_schema_extra = {
            "example": {
                "session_id": None,
                "question": "What is ROS 2?",
                "selected_text": None,
                "language": "en"
            }
        }


class ChatResponse(BaseModel):
    """Response model for chat endpoint.

    Attributes:
        session_id: Session ID for this conversation
        message_id: ID of the assistant's response message
        answer: Generated answer text
        sources: List of source citations with links
        mode: Query mode used (full_book or selected_text)
        processing_time_ms: Time taken to process request
    """

    session_id: str
    message_id: str
    answer: str
    sources: List[Dict[str, Any]] = Field(default_factory=list)
    mode: str = Field(..., pattern="^(full_book|selected_text)$")
    processing_time_ms: int = Field(..., ge=0)

    class Config:
        json_schema_extra = {
            "example": {
                "session_id": "123e4567-e89b-12d3-a456-426614174000",
                "message_id": "123e4567-e89b-12d3-a456-426614174001",
                "answer": "ROS 2 is a set of software libraries and tools for building robot applications.",
                "sources": [
                    {
                        "chunk_id": "chunk-1",
                        "chapter_name": "Chapter 2: ROS 2 Architecture",
                        "section_title": "Introduction to ROS 2",
                        "page_url": "https://example.com/chapter-02",
                        "relevance_score": 0.89,
                        "excerpt": "ROS 2 is a set of software libraries..."
                    }
                ],
                "mode": "full_book",
                "processing_time_ms": 1250
            }
        }


class ErrorResponse(BaseModel):
    """Error response model.

    Attributes:
        error_code: Error code identifier
        message: Human-readable error message
        details: Additional error details
        timestamp: Error occurrence timestamp
    """

    error_code: str
    message: str
    details: Optional[Dict[str, Any]] = None
    timestamp: datetime = Field(default_factory=datetime.utcnow)

    class Config:
        json_schema_extra = {
            "example": {
                "error_code": "VECTOR_SEARCH_ERROR",
                "message": "Failed to search vector database",
                "details": {"reason": "Connection timeout"},
                "timestamp": "2026-01-14T12:00:00Z"
            }
        }
