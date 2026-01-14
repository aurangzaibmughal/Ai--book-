"""Neon Postgres database service for chat sessions and messages.

This module provides database operations using Neon Serverless Postgres.
"""

from typing import List, Optional
from uuid import UUID
from sqlalchemy.ext.asyncio import create_async_engine, AsyncSession, async_sessionmaker
from sqlalchemy import select
from sqlalchemy.orm import selectinload

from src.core.config import settings
from src.core.exceptions import DatabaseError
from src.models.database import ChatSessionDB, ChatMessageDB
from src.models.chat import ChatSession, ChatMessage


class NeonService:
    """Service for interacting with Neon Postgres database.

    Attributes:
        engine: SQLAlchemy async engine
        async_session: Async session maker
    """

    def __init__(self) -> None:
        """Initialize Neon service with database connection."""
        try:
            self.engine = create_async_engine(
                settings.async_database_url,
                echo=False,
                pool_size=5,
                max_overflow=10,
                pool_pre_ping=True
            )
            self.async_session = async_sessionmaker(
                self.engine,
                class_=AsyncSession,
                expire_on_commit=False
            )
        except Exception as e:
            raise DatabaseError(f"Failed to initialize database connection: {str(e)}")

    async def create_session(self, user_id: Optional[UUID] = None) -> UUID:
        """Create a new chat session.

        Args:
            user_id: ID of the user (None for anonymous)

        Returns:
            UUID of the created session

        Raises:
            DatabaseError: If session creation fails
        """
        try:
            async with self.async_session() as session:
                # Create new session
                new_session = ChatSessionDB(
                    user_id=user_id,
                    is_active=True,
                    metadata={}
                )
                session.add(new_session)
                await session.commit()
                await session.refresh(new_session)

                return new_session.id

        except Exception as e:
            raise DatabaseError(f"Failed to create session: {str(e)}")

    async def get_session(self, session_id: UUID) -> Optional[ChatSession]:
        """Retrieve a chat session by ID.

        Args:
            session_id: ID of the session to retrieve

        Returns:
            ChatSession object or None if not found

        Raises:
            DatabaseError: If retrieval fails
        """
        try:
            async with self.async_session() as session:
                # Query session
                stmt = select(ChatSessionDB).where(ChatSessionDB.id == session_id)
                result = await session.execute(stmt)
                db_session = result.scalar_one_or_none()

                if db_session is None:
                    return None

                # Convert to Pydantic model
                return ChatSession(
                    id=db_session.id,
                    user_id=db_session.user_id,
                    created_at=db_session.created_at,
                    updated_at=db_session.updated_at,
                    is_active=db_session.is_active,
                    metadata=db_session.metadata or {}
                )

        except Exception as e:
            raise DatabaseError(f"Failed to retrieve session: {str(e)}")

    async def create_message(
        self,
        session_id: UUID,
        role: str,
        content: str,
        mode: str,
        selected_text: Optional[str] = None,
        sources: Optional[List[dict]] = None
    ) -> UUID:
        """Create a new chat message.

        Args:
            session_id: ID of the chat session
            role: Message role (user or assistant)
            content: Message text content
            mode: Query mode (full_book or selected_text)
            selected_text: Text selected by user (if any)
            sources: List of source citations (for assistant messages)

        Returns:
            UUID of the created message

        Raises:
            DatabaseError: If message creation fails or validation fails
        """
        # Validate role
        if role not in ["user", "assistant"]:
            raise DatabaseError(f"Invalid role: {role}. Must be 'user' or 'assistant'")

        # Validate content length
        if len(content) > 10000:
            raise DatabaseError(f"Content length exceeds maximum of 10000 characters")

        # Validate selected_text length
        if selected_text and len(selected_text) > 5000:
            raise DatabaseError(f"Selected text length exceeds maximum of 5000 characters")

        try:
            async with self.async_session() as session:
                # Create new message
                new_message = ChatMessageDB(
                    session_id=session_id,
                    role=role,
                    content=content,
                    mode=mode,
                    selected_text=selected_text,
                    sources=sources,
                    metadata={}
                )
                session.add(new_message)
                await session.commit()
                await session.refresh(new_message)

                return new_message.id

        except Exception as e:
            raise DatabaseError(f"Failed to create message: {str(e)}")

    async def get_messages(self, session_id: UUID) -> List[ChatMessage]:
        """Retrieve all messages for a chat session.

        Args:
            session_id: ID of the chat session

        Returns:
            List of ChatMessage objects ordered by creation time

        Raises:
            DatabaseError: If retrieval fails
        """
        try:
            async with self.async_session() as session:
                # Query messages
                stmt = (
                    select(ChatMessageDB)
                    .where(ChatMessageDB.session_id == session_id)
                    .order_by(ChatMessageDB.created_at)
                )
                result = await session.execute(stmt)
                db_messages = result.scalars().all()

                # Convert to Pydantic models
                messages = []
                for db_msg in db_messages:
                    message = ChatMessage(
                        id=db_msg.id,
                        session_id=db_msg.session_id,
                        role=db_msg.role,
                        content=db_msg.content,
                        mode=db_msg.mode,
                        selected_text=db_msg.selected_text,
                        sources=db_msg.sources,
                        created_at=db_msg.created_at,
                        metadata=db_msg.metadata or {}
                    )
                    messages.append(message)

                return messages

        except Exception as e:
            raise DatabaseError(f"Failed to retrieve messages: {str(e)}")

    async def get_session_history(
        self,
        user_id: UUID,
        limit: int = 10,
        offset: int = 0
    ) -> List[ChatSession]:
        """Retrieve chat session history for a user.

        Args:
            user_id: ID of the user
            limit: Maximum number of sessions to return
            offset: Number of sessions to skip

        Returns:
            List of ChatSession objects ordered by last activity

        Raises:
            DatabaseError: If retrieval fails
        """
        try:
            async with self.async_session() as session:
                # Query sessions
                stmt = (
                    select(ChatSessionDB)
                    .where(ChatSessionDB.user_id == user_id)
                    .order_by(ChatSessionDB.updated_at.desc())
                    .limit(limit)
                    .offset(offset)
                )
                result = await session.execute(stmt)
                db_sessions = result.scalars().all()

                # Convert to Pydantic models
                sessions = []
                for db_session in db_sessions:
                    chat_session = ChatSession(
                        id=db_session.id,
                        user_id=db_session.user_id,
                        created_at=db_session.created_at,
                        updated_at=db_session.updated_at,
                        is_active=db_session.is_active,
                        metadata=db_session.metadata or {}
                    )
                    sessions.append(chat_session)

                return sessions

        except Exception as e:
            raise DatabaseError(f"Failed to retrieve session history: {str(e)}")

    async def close(self) -> None:
        """Close database connection."""
        try:
            await self.engine.dispose()
        except Exception as e:
            raise DatabaseError(f"Failed to close database connection: {str(e)}")
