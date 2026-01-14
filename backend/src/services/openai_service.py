"""OpenAI service for embeddings and response generation.

This module provides AI capabilities using OpenAI's API.
"""

from typing import List, Optional
from openai import AsyncOpenAI

from src.core.config import settings
from src.core.exceptions import LLMError


class OpenAIService:
    """Service for interacting with OpenAI API.

    Attributes:
        client: OpenAI async client instance
    """

    def __init__(self) -> None:
        """Initialize OpenAI service with API client."""
        try:
            self.client = AsyncOpenAI(api_key=settings.openai_api_key)
        except Exception as e:
            raise LLMError(f"Failed to initialize OpenAI client: {str(e)}")

    async def generate_embedding(self, text: str) -> List[float]:
        """Generate embedding vector for text.

        Args:
            text: Text to embed

        Returns:
            List of floats representing the embedding vector

        Raises:
            LLMError: If embedding generation fails or text is empty
        """
        # Validate input
        if not text or not text.strip():
            raise LLMError("Cannot generate embedding for empty text")

        try:
            # Generate embedding
            response = await self.client.embeddings.create(
                model=settings.openai_embedding_model,
                input=text
            )

            # Extract embedding vector
            embedding = response.data[0].embedding

            return embedding

        except Exception as e:
            error_msg = str(e).lower()
            if "rate limit" in error_msg:
                raise LLMError(f"OpenAI API rate limit exceeded: {str(e)}")
            elif "token" in error_msg:
                raise LLMError(f"Token limit exceeded: {str(e)}")
            else:
                raise LLMError(f"Failed to generate embedding: {str(e)}")

    async def generate_response(
        self,
        question: str,
        context_chunks: List[str],
        language: str = "en",
        selected_text: Optional[str] = None
    ) -> str:
        """Generate response to user question using context.

        Args:
            question: User's question
            context_chunks: List of relevant text chunks for context
            language: Response language (en or ur)
            selected_text: Text selected by user (for context-based mode)

        Returns:
            Generated response text

        Raises:
            LLMError: If response generation fails or question is empty
        """
        # Validate input
        if not question or not question.strip():
            raise LLMError("Cannot generate response for empty question")

        try:
            # Build system prompt
            if language == "ur":
                system_prompt = (
                    "You are a helpful AI assistant for a Physical AI textbook. "
                    "Answer questions in Urdu (اردو) based on the provided context. "
                    "Be accurate, concise, and cite sources when possible."
                )
            else:
                system_prompt = (
                    "You are a helpful AI assistant for a Physical AI textbook. "
                    "Answer questions accurately and concisely based on the provided context. "
                    "Cite sources when possible."
                )

            # Build user prompt
            if selected_text:
                # Context-based mode (selected text)
                user_prompt = f"""Selected text:
{selected_text}

Question: {question}

Please answer the question based on the selected text above."""
            elif context_chunks:
                # Full-book RAG mode
                context = "\n\n".join(context_chunks)
                user_prompt = f"""Context from textbook:
{context}

Question: {question}

Please answer the question based on the context above. If the context doesn't contain enough information, say so."""
            else:
                # No context available
                user_prompt = f"""Question: {question}

I don't have enough information to answer that question based on the textbook content."""

            # Generate response
            response = await self.client.chat.completions.create(
                model=settings.openai_model,
                messages=[
                    {"role": "system", "content": system_prompt},
                    {"role": "user", "content": user_prompt}
                ],
                temperature=settings.openai_temperature,
                max_tokens=settings.openai_max_tokens
            )

            # Extract response text
            answer = response.choices[0].message.content

            return answer

        except Exception as e:
            raise LLMError(f"Failed to generate response: {str(e)}")
