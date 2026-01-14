"""Chat router for handling chat requests.

This module provides endpoints for chat interactions with the RAG system.
"""

from fastapi import APIRouter, HTTPException, status
from typing import Dict, Any
import time
from uuid import UUID

from src.models.chat import ChatRequest, ChatResponse
from src.services.openai_service import OpenAIService
from src.services.qdrant_service import QdrantService
from src.services.neon_service import NeonService
from src.core.exceptions import VectorSearchError, LLMError, DatabaseError

# Initialize router
router = APIRouter(prefix="/v1", tags=["chat"])

# Initialize services (singleton instances)
openai_service = OpenAIService()
qdrant_service = QdrantService()
neon_service = NeonService()


@router.post("/chat", response_model=ChatResponse)
async def chat(request: ChatRequest) -> ChatResponse:
    """Handle chat requests with RAG or selected-text mode.

    This endpoint processes user questions using either:
    - Full-book RAG mode: Vector search + LLM response with citations
    - Selected-text mode: Direct LLM response using selected text as context

    Args:
        request: ChatRequest with question, optional session_id, selected_text, language

    Returns:
        ChatResponse with answer, sources, mode, and processing time

    Raises:
        HTTPException: If processing fails
    """
    start_time = time.time()

    try:
        # Determine query mode
        mode = "selected_text" if request.selected_text else "full_book"

        # Get or create session
        if request.session_id:
            # Use existing session
            session_id_uuid = UUID(request.session_id)
            existing_session = await neon_service.get_session(session_id_uuid)
            if not existing_session:
                raise HTTPException(
                    status_code=status.HTTP_404_NOT_FOUND,
                    detail=f"Session {request.session_id} not found"
                )
            session_id = session_id_uuid
        else:
            # Create new session
            session_id = await neon_service.create_session(user_id=None)

        # Store user message
        await neon_service.create_message(
            session_id=session_id,
            role="user",
            content=request.question,
            mode=mode,
            selected_text=request.selected_text,
            sources=None
        )

        # Process based on mode
        sources = []
        context_chunks = []

        if mode == "full_book":
            # Full-book RAG mode: Vector search + context
            try:
                # Generate embedding for question
                query_embedding = await openai_service.generate_embedding(request.question)

                # Search for similar chunks
                similar_chunks = await qdrant_service.search_similar_chunks(
                    query_embedding=query_embedding,
                    top_k=5,
                    score_threshold=0.7
                )

                # Extract context and build sources
                for chunk in similar_chunks:
                    context_chunks.append(chunk.content)
                    sources.append({
                        "chunk_id": chunk.chunk_id,
                        "chapter_name": chunk.chapter_name,
                        "section_title": chunk.section_title,
                        "page_url": chunk.page_url,
                        "relevance_score": chunk.relevance_score,
                        "excerpt": chunk.content[:200] + "..." if len(chunk.content) > 200 else chunk.content
                    })

            except VectorSearchError as e:
                raise HTTPException(
                    status_code=status.HTTP_503_SERVICE_UNAVAILABLE,
                    detail=f"Vector search failed: {str(e)}"
                )

        # Generate response
        try:
            answer = await openai_service.generate_response(
                question=request.question,
                context_chunks=context_chunks,
                language=request.language,
                selected_text=request.selected_text
            )
        except LLMError as e:
            raise HTTPException(
                status_code=status.HTTP_503_SERVICE_UNAVAILABLE,
                detail=f"LLM response generation failed: {str(e)}"
            )

        # Store assistant message
        message_id = await neon_service.create_message(
            session_id=session_id,
            role="assistant",
            content=answer,
            mode=mode,
            selected_text=None,
            sources=sources if sources else None
        )

        # Calculate processing time
        processing_time_ms = int((time.time() - start_time) * 1000)

        # Return response
        return ChatResponse(
            session_id=str(session_id),
            message_id=str(message_id),
            answer=answer,
            sources=sources,
            mode=mode,
            processing_time_ms=processing_time_ms
        )

    except DatabaseError as e:
        raise HTTPException(
            status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
            detail=f"Database error: {str(e)}"
        )
    except Exception as e:
        raise HTTPException(
            status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
            detail=f"Unexpected error: {str(e)}"
        )


@router.get("/chat/history")
async def get_chat_history(user_id: str, limit: int = 10, offset: int = 0) -> Dict[str, Any]:
    """Retrieve chat history for a user.

    Args:
        user_id: User identifier
        limit: Maximum number of sessions to return
        offset: Number of sessions to skip

    Returns:
        Dict with list of chat sessions

    Raises:
        HTTPException: If retrieval fails
    """
    try:
        user_id_uuid = UUID(user_id)
        sessions = await neon_service.get_session_history(
            user_id=user_id_uuid,
            limit=limit,
            offset=offset
        )

        return {
            "sessions": [
                {
                    "id": str(session.id),
                    "created_at": session.created_at.isoformat(),
                    "updated_at": session.updated_at.isoformat(),
                    "is_active": session.is_active
                }
                for session in sessions
            ],
            "total": len(sessions),
            "limit": limit,
            "offset": offset
        }

    except DatabaseError as e:
        raise HTTPException(
            status_code=status.HTTP_500_INTERNAL_SERVER_ERROR,
            detail=f"Database error: {str(e)}"
        )
    except ValueError:
        raise HTTPException(
            status_code=status.HTTP_400_BAD_REQUEST,
            detail="Invalid user_id format"
        )
