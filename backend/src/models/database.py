"""Database models for the RAG chatbot.

This module defines SQLAlchemy ORM models for database tables.
"""

from datetime import datetime
from uuid import UUID, uuid4
from typing import Optional, Dict, Any
from sqlalchemy import Column, String, Text, Boolean, ForeignKey, CheckConstraint, TIMESTAMP
from sqlalchemy.dialects.postgresql import UUID as PGUUID, JSONB
from sqlalchemy.ext.declarative import declarative_base
from sqlalchemy.orm import relationship

Base = declarative_base()


class ChatSessionDB(Base):
    """SQLAlchemy model for chat_sessions table.

    Attributes:
        id: Unique session identifier
        user_id: ID of the user (None for anonymous)
        created_at: Session creation timestamp
        updated_at: Last activity timestamp
        is_active: Whether session is active
        metadata: Additional metadata (JSONB)
        messages: Relationship to chat messages
    """

    __tablename__ = "chat_sessions"

    id = Column(PGUUID(as_uuid=True), primary_key=True, default=uuid4)
    user_id = Column(PGUUID(as_uuid=True), nullable=True)
    created_at = Column(TIMESTAMP(timezone=True), nullable=False, default=datetime.utcnow)
    updated_at = Column(TIMESTAMP(timezone=True), nullable=False, default=datetime.utcnow, onupdate=datetime.utcnow)
    is_active = Column(Boolean, nullable=False, default=True)
    extra_metadata = Column(JSONB, nullable=True)

    # Relationship to messages
    messages = relationship("ChatMessageDB", back_populates="session", cascade="all, delete-orphan")

    def __repr__(self) -> str:
        return f"<ChatSession(id={self.id}, user_id={self.user_id}, is_active={self.is_active})>"


class ChatMessageDB(Base):
    """SQLAlchemy model for chat_messages table.

    Attributes:
        id: Unique message identifier
        session_id: ID of the chat session
        role: Message role (user or assistant)
        content: Message text content
        mode: Query mode used (full_book or selected_text)
        selected_text: Text selected by user (if any)
        sources: List of source citations (JSONB)
        created_at: Message creation timestamp
        metadata: Additional metadata (JSONB)
        session: Relationship to chat session
    """

    __tablename__ = "chat_messages"

    id = Column(PGUUID(as_uuid=True), primary_key=True, default=uuid4)
    session_id = Column(PGUUID(as_uuid=True), ForeignKey("chat_sessions.id", ondelete="CASCADE"), nullable=False)
    role = Column(String(20), nullable=False)
    content = Column(Text, nullable=False)
    mode = Column(String(20), nullable=False)
    selected_text = Column(Text, nullable=True)
    sources = Column(JSONB, nullable=True)
    created_at = Column(TIMESTAMP(timezone=True), nullable=False, default=datetime.utcnow)
    extra_metadata = Column(JSONB, nullable=True)

    # Relationship to session
    session = relationship("ChatSessionDB", back_populates="messages")

    # Constraints
    __table_args__ = (
        CheckConstraint("role IN ('user', 'assistant')", name="check_role"),
        CheckConstraint("mode IN ('full_book', 'selected_text')", name="check_mode"),
        CheckConstraint("LENGTH(content) <= 10000", name="check_content_length"),
        CheckConstraint("selected_text IS NULL OR LENGTH(selected_text) <= 5000", name="check_selected_text_length"),
    )

    def __repr__(self) -> str:
        return f"<ChatMessage(id={self.id}, session_id={self.session_id}, role={self.role}, mode={self.mode})>"
