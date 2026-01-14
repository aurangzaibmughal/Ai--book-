# Data Model: RAG Chatbot Integration

**Feature**: RAG Chatbot Integration
**Branch**: 001-rag-chatbot
**Date**: 2026-01-14
**Status**: Complete

## Overview

This document defines the data entities for the RAG chatbot system. All entities are implemented as Pydantic models for validation and serialization. Database entities use SQLAlchemy models with async support.

## Core Entities

### 1. ChatMessage

**Purpose**: Represents a single message in a conversation (user question or system response)

**Attributes**:
- `id`: UUID - Unique message identifier
- `session_id`: UUID - Reference to parent ChatSession
- `role`: Enum["user", "assistant"] - Message sender
- `content`: str - Message text (max 10,000 characters)
- `mode`: Enum["full_book", "selected_text"] - Query mode used
- `selected_text`: Optional[str] - Text selected by user (if mode=selected_text)
- `sources`: List[SourceCitation] - Source citations for assistant messages
- `created_at`: datetime - Message timestamp (UTC)
- `metadata`: Optional[Dict] - Additional metadata (language, model version)

**Validation Rules**:
- `content` must not be empty
- `content` length: 1-10,000 characters
- `role` must be "user" or "assistant"
- `mode` must be "full_book" or "selected_text"
- `selected_text` length: max 5,000 characters (if provided)
- `sources` only present for assistant messages
- `created_at` must be UTC timezone

**Relationships**:
- Belongs to one ChatSession (many-to-one)
- Contains zero or more SourceCitations (one-to-many)

**State Transitions**:
- Created → Persisted (immutable after creation)

**Example**:
```json
{
  "id": "550e8400-e29b-41d4-a716-446655440000",
  "session_id": "660e8400-e29b-41d4-a716-446655440001",
  "role": "user",
  "content": "What is ROS 2?",
  "mode": "full_book",
  "selected_text": null,
  "sources": [],
  "created_at": "2026-01-14T10:30:00Z",
  "metadata": {"language": "en"}
}
```

### 2. ChatSession

**Purpose**: Represents a conversation session containing multiple messages

**Attributes**:
- `id`: UUID - Unique session identifier
- `user_id`: Optional[UUID] - Reference to authenticated user (null for anonymous)
- `messages`: List[ChatMessage] - Ordered list of messages
- `created_at`: datetime - Session start timestamp (UTC)
- `updated_at`: datetime - Last activity timestamp (UTC)
- `is_active`: bool - Whether session is currently active
- `metadata`: Optional[Dict] - Session metadata (device, browser, language)

**Validation Rules**:
- `id` must be unique
- `messages` ordered by created_at ascending
- `updated_at` >= `created_at`
- `is_active` defaults to true
- Anonymous sessions (user_id=null) expire after 24 hours

**Relationships**:
- Contains zero or more ChatMessages (one-to-many)
- Optionally belongs to one User (many-to-one, P4 feature)

**State Transitions**:
- Created → Active (first message added)
- Active → Inactive (user closes chat or timeout)
- Inactive → Archived (after retention period)

**Example**:
```json
{
  "id": "660e8400-e29b-41d4-a716-446655440001",
  "user_id": null,
  "messages": [...],
  "created_at": "2026-01-14T10:30:00Z",
  "updated_at": "2026-01-14T10:35:00Z",
  "is_active": true,
  "metadata": {"device": "desktop", "browser": "Chrome"}
}
```

### 3. DocumentChunk

**Purpose**: Represents a segment of textbook content with embedding vector

**Attributes**:
- `id`: UUID - Unique chunk identifier
- `content`: str - Text content (512 tokens typical)
- `chapter_name`: str - Chapter title
- `section_title`: Optional[str] - Section heading
- `page_url`: str - Full URL to source page
- `embedding`: List[float] - Vector embedding (1536 dimensions for text-ada-002)
- `token_count`: int - Number of tokens in content
- `chunk_index`: int - Position in source document
- `created_at`: datetime - Ingestion timestamp (UTC)
- `metadata`: Optional[Dict] - Additional metadata (language, version)

**Validation Rules**:
- `content` must not be empty
- `content` length: 10-2000 characters
- `chapter_name` must not be empty
- `page_url` must be valid URL
- `embedding` must have exactly 1536 dimensions
- `token_count` must be positive
- `chunk_index` must be non-negative

**Relationships**:
- Referenced by SourceCitations (one-to-many)
- No direct relationships (stored in Qdrant vector database)

**Storage**:
- Stored in Qdrant Cloud with metadata filtering
- Indexed by embedding vector (HNSW algorithm)

**Example**:
```json
{
  "id": "770e8400-e29b-41d4-a716-446655440002",
  "content": "ROS 2 (Robot Operating System 2) is a set of software libraries...",
  "chapter_name": "Chapter 2: ROS 2 Architecture",
  "section_title": "Introduction to ROS 2",
  "page_url": "https://textbook.example.com/chapters/chapter-02-ros2-architecture",
  "embedding": [0.123, -0.456, ...],
  "token_count": 487,
  "chunk_index": 0,
  "created_at": "2026-01-14T09:00:00Z",
  "metadata": {"language": "en", "version": "1.0"}
}
```

### 4. SourceCitation

**Purpose**: Represents a reference to source material in assistant responses

**Attributes**:
- `chunk_id`: UUID - Reference to DocumentChunk
- `chapter_name`: str - Chapter title (denormalized for display)
- `section_title`: Optional[str] - Section heading (denormalized)
- `page_url`: str - Full URL to source page (denormalized)
- `relevance_score`: float - Similarity score (0.0-1.0)
- `excerpt`: str - Relevant text excerpt (max 200 characters)

**Validation Rules**:
- `chunk_id` must reference valid DocumentChunk
- `chapter_name` must not be empty
- `page_url` must be valid URL
- `relevance_score` must be between 0.0 and 1.0
- `excerpt` length: 10-200 characters

**Relationships**:
- References one DocumentChunk (many-to-one)
- Embedded in ChatMessage (composition)

**Example**:
```json
{
  "chunk_id": "770e8400-e29b-41d4-a716-446655440002",
  "chapter_name": "Chapter 2: ROS 2 Architecture",
  "section_title": "Introduction to ROS 2",
  "page_url": "https://textbook.example.com/chapters/chapter-02-ros2-architecture",
  "relevance_score": 0.89,
  "excerpt": "ROS 2 is a set of software libraries and tools for building robot applications..."
}
```

### 5. UserPreference (P4 - Optional)

**Purpose**: Represents user settings and preferences

**Attributes**:
- `user_id`: UUID - Unique user identifier
- `language`: Enum["en", "ur"] - Preferred language
- `chat_history_enabled`: bool - Whether to persist chat history
- `personalization_enabled`: bool - Whether to use personalized responses
- `created_at`: datetime - Preference creation timestamp (UTC)
- `updated_at`: datetime - Last update timestamp (UTC)

**Validation Rules**:
- `user_id` must be unique
- `language` must be "en" or "ur"
- `updated_at` >= `created_at`

**Relationships**:
- Belongs to one User (one-to-one)

**State Transitions**:
- Created → Updated (user changes preferences)

**Example**:
```json
{
  "user_id": "880e8400-e29b-41d4-a716-446655440003",
  "language": "en",
  "chat_history_enabled": true,
  "personalization_enabled": false,
  "created_at": "2026-01-14T10:00:00Z",
  "updated_at": "2026-01-14T10:00:00Z"
}
```

## Request/Response Models

### ChatRequest

**Purpose**: Request payload for chat endpoints

**Attributes**:
- `session_id`: Optional[UUID] - Existing session ID (null for new session)
- `question`: str - User question (1-1000 characters)
- `selected_text`: Optional[str] - Selected text for context (max 5000 characters)
- `language`: Optional[str] - Preferred response language (default: "en")

**Validation Rules**:
- `question` must not be empty
- `question` length: 1-1000 characters
- `selected_text` length: max 5000 characters (if provided)
- `language` must be "en" or "ur" (if provided)

**Example**:
```json
{
  "session_id": "660e8400-e29b-41d4-a716-446655440001",
  "question": "What is ROS 2?",
  "selected_text": null,
  "language": "en"
}
```

### ChatResponse

**Purpose**: Response payload for chat endpoints

**Attributes**:
- `session_id`: UUID - Session identifier
- `message_id`: UUID - New message identifier
- `answer`: str - Assistant response
- `sources`: List[SourceCitation] - Source citations
- `mode`: Enum["full_book", "selected_text"] - Query mode used
- `processing_time_ms`: int - Response generation time

**Example**:
```json
{
  "session_id": "660e8400-e29b-41d4-a716-446655440001",
  "message_id": "550e8400-e29b-41d4-a716-446655440000",
  "answer": "ROS 2 (Robot Operating System 2) is a set of software libraries...",
  "sources": [...],
  "mode": "full_book",
  "processing_time_ms": 1450
}
```

### ErrorResponse

**Purpose**: Standardized error response format

**Attributes**:
- `error_code`: str - Machine-readable error code
- `message`: str - User-friendly error message
- `details`: Optional[Dict] - Additional error details
- `timestamp`: datetime - Error timestamp (UTC)

**Example**:
```json
{
  "error_code": "VECTOR_SEARCH_FAILED",
  "message": "I couldn't find information about this topic in the textbook",
  "details": {"query": "quantum computing"},
  "timestamp": "2026-01-14T10:35:00Z"
}
```

## Database Schema (Neon Postgres)

### chat_sessions Table

```sql
CREATE TABLE chat_sessions (
    id UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    user_id UUID NULL,  -- NULL for anonymous sessions
    created_at TIMESTAMP WITH TIME ZONE NOT NULL DEFAULT NOW(),
    updated_at TIMESTAMP WITH TIME ZONE NOT NULL DEFAULT NOW(),
    is_active BOOLEAN NOT NULL DEFAULT TRUE,
    metadata JSONB NULL,
    CONSTRAINT fk_user FOREIGN KEY (user_id) REFERENCES users(id) ON DELETE CASCADE
);

CREATE INDEX idx_chat_sessions_user_id ON chat_sessions(user_id);
CREATE INDEX idx_chat_sessions_created_at ON chat_sessions(created_at);
CREATE INDEX idx_chat_sessions_is_active ON chat_sessions(is_active);
```

### chat_messages Table

```sql
CREATE TABLE chat_messages (
    id UUID PRIMARY KEY DEFAULT gen_random_uuid(),
    session_id UUID NOT NULL,
    role VARCHAR(20) NOT NULL CHECK (role IN ('user', 'assistant')),
    content TEXT NOT NULL CHECK (LENGTH(content) <= 10000),
    mode VARCHAR(20) NOT NULL CHECK (mode IN ('full_book', 'selected_text')),
    selected_text TEXT NULL CHECK (LENGTH(selected_text) <= 5000),
    sources JSONB NULL,  -- Array of SourceCitation objects
    created_at TIMESTAMP WITH TIME ZONE NOT NULL DEFAULT NOW(),
    metadata JSONB NULL,
    CONSTRAINT fk_session FOREIGN KEY (session_id) REFERENCES chat_sessions(id) ON DELETE CASCADE
);

CREATE INDEX idx_chat_messages_session_id ON chat_messages(session_id);
CREATE INDEX idx_chat_messages_created_at ON chat_messages(created_at);
```

### user_preferences Table (P4 - Optional)

```sql
CREATE TABLE user_preferences (
    user_id UUID PRIMARY KEY,
    language VARCHAR(2) NOT NULL CHECK (language IN ('en', 'ur')),
    chat_history_enabled BOOLEAN NOT NULL DEFAULT TRUE,
    personalization_enabled BOOLEAN NOT NULL DEFAULT FALSE,
    created_at TIMESTAMP WITH TIME ZONE NOT NULL DEFAULT NOW(),
    updated_at TIMESTAMP WITH TIME ZONE NOT NULL DEFAULT NOW(),
    CONSTRAINT fk_user FOREIGN KEY (user_id) REFERENCES users(id) ON DELETE CASCADE
);
```

## Vector Storage Schema (Qdrant)

### Collection: textbook_chunks

**Configuration**:
- Vector size: 1536 (text-embedding-ada-002)
- Distance metric: Cosine similarity
- Index: HNSW (Hierarchical Navigable Small World)

**Payload Schema**:
```json
{
  "chunk_id": "UUID string",
  "content": "Text content",
  "chapter_name": "Chapter title",
  "section_title": "Section heading or null",
  "page_url": "Full URL",
  "token_count": 487,
  "chunk_index": 0,
  "language": "en",
  "version": "1.0"
}
```

**Filters**:
- Filter by chapter_name for chapter-specific queries
- Filter by language for multilingual support (P4)

## Data Flow

### Chat Query Flow

1. User submits question via ChatRequest
2. System creates/retrieves ChatSession
3. System creates ChatMessage (role=user)
4. System generates embedding for question
5. System searches Qdrant for similar DocumentChunks
6. System retrieves top 5 chunks with relevance_score > 0.7
7. System generates response using OpenAI GPT-4
8. System creates SourceCitations from retrieved chunks
9. System creates ChatMessage (role=assistant) with sources
10. System updates ChatSession.updated_at
11. System returns ChatResponse

### Data Ingestion Flow

1. Script scans docs/ directory for markdown files
2. Script extracts metadata (chapter, section, URL)
3. Script chunks text using tiktoken (512 tokens, 50 overlap)
4. Script generates embeddings using OpenAI API
5. Script creates DocumentChunk objects
6. Script stores chunks in Qdrant with metadata
7. Script logs progress and errors

## Data Retention

### Chat History
- Anonymous sessions: 24 hours (session-only)
- Authenticated sessions: 90 days (configurable)
- Soft delete: is_active=false, physical delete after retention period

### Document Chunks
- Permanent storage (updated when content changes)
- Versioning support for content updates
- Old versions archived, not deleted

## Performance Considerations

### Database Indexes
- Primary keys: UUID with gen_random_uuid()
- Foreign keys: Indexed for join performance
- Timestamps: Indexed for range queries
- is_active: Indexed for filtering active sessions

### Query Optimization
- Limit chat history queries to last 50 messages
- Use pagination for session history (P3)
- Batch insert for message creation
- Connection pooling (max 5 connections for free tier)

### Vector Search Optimization
- HNSW index for fast approximate search
- Limit results to top 5 chunks
- Relevance threshold: 0.7 (filter low-quality matches)
- Metadata filtering before vector search

## Security Considerations

### Data Validation
- All inputs validated with Pydantic models
- SQL injection prevention via SQLAlchemy parameterized queries
- XSS prevention via content sanitization
- Length limits enforced at model level

### Data Privacy
- Anonymous sessions: No PII stored
- Authenticated sessions: User consent required (P4)
- Chat history: User can delete anytime (P4)
- No logging of sensitive user data

## Testing Strategy

### Unit Tests
- Test Pydantic model validation rules
- Test SQLAlchemy model relationships
- Test data transformation functions
- Mock external dependencies

### Integration Tests
- Test database CRUD operations
- Test vector search with test collection
- Test data flow end-to-end
- Test error handling and edge cases
