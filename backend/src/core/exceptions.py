"""Custom exception hierarchy for the RAG chatbot backend.

This module defines custom exceptions for different error scenarios.
"""

from typing import Optional, Dict, Any


class ChatbotException(Exception):
    """Base exception for all chatbot errors."""

    def __init__(
        self,
        message: str,
        error_code: str,
        details: Optional[Dict[str, Any]] = None
    ) -> None:
        """Initialize chatbot exception.

        Args:
            message: User-friendly error message
            error_code: Machine-readable error code
            details: Additional error details
        """
        super().__init__(message)
        self.message = message
        self.error_code = error_code
        self.details = details or {}


class VectorSearchError(ChatbotException):
    """Exception raised when vector search fails."""

    def __init__(
        self,
        message: str = "Unable to search textbook content. Please try again.",
        details: Optional[Dict[str, Any]] = None
    ) -> None:
        """Initialize vector search error.

        Args:
            message: User-friendly error message
            details: Additional error details
        """
        super().__init__(
            message=message,
            error_code="VECTOR_SEARCH_FAILED",
            details=details
        )


class LLMError(ChatbotException):
    """Exception raised when LLM generation fails."""

    def __init__(
        self,
        message: str = "Unable to generate response. Please try again.",
        details: Optional[Dict[str, Any]] = None
    ) -> None:
        """Initialize LLM error.

        Args:
            message: User-friendly error message
            details: Additional error details
        """
        super().__init__(
            message=message,
            error_code="LLM_ERROR",
            details=details
        )


class DatabaseError(ChatbotException):
    """Exception raised when database operations fail."""

    def __init__(
        self,
        message: str = "Database operation failed. Please try again.",
        details: Optional[Dict[str, Any]] = None
    ) -> None:
        """Initialize database error.

        Args:
            message: User-friendly error message
            details: Additional error details
        """
        super().__init__(
            message=message,
            error_code="DATABASE_ERROR",
            details=details
        )


class ValidationError(ChatbotException):
    """Exception raised when input validation fails."""

    def __init__(
        self,
        message: str,
        details: Optional[Dict[str, Any]] = None
    ) -> None:
        """Initialize validation error.

        Args:
            message: User-friendly error message
            details: Additional error details (field, constraint, etc.)
        """
        super().__init__(
            message=message,
            error_code="VALIDATION_ERROR",
            details=details
        )


class RateLimitError(ChatbotException):
    """Exception raised when rate limit is exceeded."""

    def __init__(
        self,
        message: str = "Too many requests. Please try again later.",
        details: Optional[Dict[str, Any]] = None
    ) -> None:
        """Initialize rate limit error.

        Args:
            message: User-friendly error message
            details: Additional error details (limit, window, etc.)
        """
        super().__init__(
            message=message,
            error_code="RATE_LIMIT_EXCEEDED",
            details=details
        )
