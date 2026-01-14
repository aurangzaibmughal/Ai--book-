# Research: RAG Chatbot Integration

**Feature**: RAG Chatbot Integration
**Branch**: 001-rag-chatbot
**Date**: 2026-01-14
**Status**: Complete

## Overview

This document captures research findings and technology decisions for implementing a RAG (Retrieval-Augmented Generation) chatbot for the Physical AI textbook. All decisions prioritize free tier compatibility, production-ready patterns, and alignment with the project constitution.

## Technology Decisions

### 1. Backend Framework: FastAPI 0.104+

**Decision**: Use FastAPI as the backend framework

**Rationale**:
- Native async/await support for concurrent request handling (required for 100+ concurrent users)
- Automatic OpenAPI/Swagger documentation generation (constitution requirement VI)
- Built-in Pydantic validation (security requirement V)
- Type hints throughout (code quality requirement I)
- Excellent performance for API workloads (<2s response time requirement)
- Strong ecosystem for Python 3.11+

**Alternatives Considered**:
- Flask: Lacks native async support, requires extensions for OpenAPI
- Django: Too heavyweight for API-only service, slower startup
- Starlette: Lower-level, FastAPI provides better developer experience

**Best Practices**:
- Use dependency injection for services (testability)
- Separate routers by domain (chat, health)
- Implement middleware for cross-cutting concerns (CORS, rate limiting)
- Use Pydantic models for request/response validation

### 2. Vector Database: Qdrant Cloud

**Decision**: Use Qdrant Cloud for vector embeddings storage

**Rationale**:
- Free tier: 1GB storage, 100K vectors (sufficient for 50-100 chapters)
- Native Python client with async support
- High-performance vector similarity search (<100ms typical)
- Metadata filtering capabilities (filter by chapter, section)
- Cloud-hosted (no infrastructure management)
- HNSW algorithm for fast approximate nearest neighbor search

**Alternatives Considered**:
- Pinecone: Free tier limited to 1 index, less flexible metadata
- Weaviate: Requires self-hosting, more complex setup
- ChromaDB: Primarily for local development, less production-ready
- FAISS: Requires manual persistence and scaling

**Best Practices**:
- Use collections with proper indexing configuration
- Store metadata (chapter_name, section_title, page_url) with vectors
- Implement connection pooling for concurrent requests
- Use batch operations for embedding ingestion
- Set appropriate similarity thresholds (0.7-0.8 for relevance)

### 3. LLM Provider: OpenAI GPT-4

**Decision**: Use OpenAI GPT-4 for response generation and text-ada-002 for embeddings

**Rationale**:
- GPT-4: Superior reasoning and instruction following for accurate answers
- text-embedding-ada-002: 1536 dimensions, cost-effective, high quality
- Proven reliability and uptime (99.9%+)
- Comprehensive Python SDK with async support
- Streaming support for better UX (future enhancement)
- Function calling for structured outputs (citations)

**Alternatives Considered**:
- GPT-3.5-turbo: Lower cost but less accurate for complex technical content
- Anthropic Claude: Excellent quality but higher cost, no free tier
- Open-source models (Llama 2): Requires self-hosting, higher latency

**Best Practices**:
- Use system prompts to enforce citation format
- Implement token counting (tiktoken) to stay within limits
- Set temperature=0.3 for consistent, factual responses
- Use max_tokens limits to control costs
- Implement retry logic with exponential backoff
- Cache embeddings to avoid regeneration

### 4. Database: Neon Serverless Postgres

**Decision**: Use Neon Serverless Postgres for chat history persistence

**Rationale**:
- Free tier: 0.5GB storage, 100 hours compute/month
- Serverless architecture (auto-scaling, auto-pause)
- PostgreSQL compatibility (SQLAlchemy support)
- Built-in connection pooling
- Branching support for development/staging
- Low latency (<50ms typical)

**Alternatives Considered**:
- Supabase: Similar offering but less generous free tier
- PlanetScale: MySQL-based, less feature-rich for free tier
- MongoDB Atlas: NoSQL not ideal for relational chat history
- SQLite: Not suitable for concurrent users

**Best Practices**:
- Use SQLAlchemy 2.0 async engine
- Implement connection pooling (max 5 connections for free tier)
- Create indexes on session_id and user_id
- Use UTC timestamps for all datetime fields
- Implement soft deletes for chat history
- Set appropriate retention policies (30-90 days)

### 5. Text Chunking: tiktoken

**Decision**: Use tiktoken for token-aware text chunking

**Rationale**:
- Official OpenAI tokenizer (accurate token counting)
- Fast C-based implementation
- Supports all OpenAI models (GPT-4, text-ada-002)
- Prevents token limit errors during embedding generation
- Enables precise chunk size control

**Alternatives Considered**:
- LangChain TextSplitter: Higher-level but adds dependency weight
- Simple character splitting: Inaccurate, can split mid-token
- Sentence splitting: Doesn't account for token limits

**Best Practices**:
- Chunk size: 512 tokens (balance between context and granularity)
- Overlap: 50 tokens (preserve context across chunks)
- Preserve markdown structure (don't split code blocks)
- Include metadata in each chunk (chapter, section, URL)
- Handle special characters and code snippets properly

### 6. Deployment: Railway.app or Render.com

**Decision**: Use Railway.app (primary) or Render.com (fallback) for backend deployment

**Rationale**:
- Railway.app free tier: $5 credit/month, sufficient for MVP
- Render.com free tier: 750 hours/month, auto-sleep after inactivity
- Both support Docker deployments
- Environment variable management
- Automatic HTTPS
- GitHub integration for CI/CD
- Logs and monitoring included

**Alternatives Considered**:
- Heroku: No longer offers free tier
- AWS Lambda: Cold start latency issues for <2s requirement
- Google Cloud Run: More complex setup, billing surprises
- Self-hosted VPS: Requires infrastructure management

**Best Practices**:
- Use Dockerfile for consistent deployments
- Set health check endpoint for uptime monitoring
- Configure auto-restart on failure
- Use environment variables for all secrets
- Implement graceful shutdown handling
- Monitor resource usage to stay within free tier

### 7. Rate Limiting: slowapi

**Decision**: Use slowapi for rate limiting middleware

**Rationale**:
- FastAPI-compatible wrapper for limits library
- In-memory rate limiting (no Redis required for MVP)
- Flexible rate limit rules (per IP, per user)
- Minimal performance overhead
- Easy to configure and test

**Alternatives Considered**:
- Redis-based rate limiting: Requires additional infrastructure
- Custom middleware: More development effort, error-prone
- API Gateway rate limiting: Not available on free tier deployments

**Best Practices**:
- Limit: 60 requests per minute per IP (prevents abuse)
- Separate limits for authenticated vs. anonymous users
- Return 429 status with Retry-After header
- Log rate limit violations for monitoring
- Whitelist health check endpoint

## Architecture Patterns

### Service Layer Pattern

**Decision**: Implement service layer for business logic separation

**Rationale**:
- Aligns with constitution requirement II (separation of concerns)
- Enables independent unit testing of business logic
- Facilitates mocking for integration tests
- Improves code reusability across endpoints

**Implementation**:
- QdrantService: Vector search, embedding storage
- OpenAIService: LLM responses, embedding generation
- NeonService: Chat history CRUD operations

### Dependency Injection

**Decision**: Use FastAPI's dependency injection system

**Rationale**:
- Testability (easy to mock services)
- Lifecycle management (connection pooling)
- Clean separation of concerns
- Type-safe dependencies

**Implementation**:
```python
# Example pattern (not actual code)
async def get_qdrant_service() -> QdrantService:
    return QdrantService(config.qdrant_url, config.qdrant_api_key)

@router.post("/chat")
async def chat(
    request: ChatRequest,
    qdrant: QdrantService = Depends(get_qdrant_service)
):
    # Use qdrant service
```

### Error Handling Strategy

**Decision**: Custom exception hierarchy with FastAPI exception handlers

**Rationale**:
- User-friendly error messages (constitution requirement IV)
- Consistent error response format
- Proper HTTP status codes
- Logging for debugging

**Implementation**:
- Custom exceptions: VectorSearchError, LLMError, DatabaseError
- Exception handlers return structured JSON responses
- 4xx for client errors, 5xx for server errors
- Bilingual error messages (English + Urdu for P4)

## Data Pipeline Strategy

### Ingestion Process

**Decision**: Batch processing with incremental updates

**Rationale**:
- One-time full ingestion for initial setup
- Incremental updates when content changes
- Efficient use of API quotas
- Reproducible process

**Implementation**:
1. Scan docs/ directory for markdown files
2. Extract metadata (chapter, section, URL)
3. Chunk text with tiktoken (512 tokens, 50 overlap)
4. Generate embeddings in batches (100 chunks per batch)
5. Store in Qdrant with metadata
6. Track processed files to enable incremental updates

### Embedding Generation

**Decision**: Batch embedding generation with retry logic

**Rationale**:
- OpenAI API has rate limits (3000 requests/min)
- Batch processing reduces API calls
- Retry logic handles transient failures
- Progress tracking for long-running jobs

**Implementation**:
- Batch size: 100 chunks per API call
- Exponential backoff: 1s, 2s, 4s, 8s
- Progress logging every 100 chunks
- Checkpoint saving for resume capability

## Performance Optimization

### Response Time Budget

**Target**: <2 seconds for 95% of queries

**Breakdown**:
- Vector search: <200ms (Qdrant)
- LLM generation: <1500ms (OpenAI GPT-4)
- Database operations: <100ms (Neon)
- Network overhead: <200ms
- Total: ~2000ms

**Optimization Strategies**:
- Use async/await throughout
- Implement connection pooling
- Cache frequently accessed data (future)
- Monitor p95 latency in production
- Set timeouts on external API calls

### Concurrent User Handling

**Target**: 100 concurrent users

**Strategy**:
- FastAPI async workers (4-8 workers)
- Connection pooling (Qdrant, Neon, OpenAI)
- Rate limiting to prevent overload
- Horizontal scaling if needed (Railway/Render)

## Security Considerations

### Input Validation

**Decision**: Pydantic models with strict validation

**Implementation**:
- Max question length: 1000 characters
- Sanitize HTML/JavaScript in user input
- Validate selected text length (<5000 characters)
- Reject malformed requests with 400 status

### API Key Management

**Decision**: Environment variables with .env files

**Implementation**:
- .env.example template (no secrets)
- .env file in .gitignore
- Separate keys for dev/staging/production
- Rotate keys periodically

### CORS Configuration

**Decision**: Whitelist Vercel deployment domains

**Implementation**:
- Allow origins: https://your-site.vercel.app
- Allow methods: GET, POST, OPTIONS
- Allow headers: Content-Type, Authorization
- Credentials: true (for future auth)

## Testing Strategy

### Unit Tests

**Coverage**: All service functions

**Tools**: pytest, pytest-asyncio, pytest-mock

**Approach**:
- Mock external dependencies (Qdrant, OpenAI, Neon)
- Test success and error scenarios
- Test edge cases (empty results, timeouts)
- Aim for 80%+ coverage

### Integration Tests

**Coverage**: All API endpoints

**Tools**: pytest, httpx (async client)

**Approach**:
- Test full request/response cycle
- Use test database and mock vector store
- Test CORS, rate limiting, error handling
- Test concurrent requests

## Monitoring and Observability

### Logging

**Decision**: Structured logging with Python logging module

**Implementation**:
- Log levels: DEBUG (dev), INFO (prod)
- Log format: JSON for production
- Log context: request_id, user_id, timestamp
- Log external API calls and latencies

### Metrics (Future)

**Considerations**:
- Response time percentiles (p50, p95, p99)
- Error rates by endpoint
- Rate limit violations
- External API usage and costs
- Database connection pool utilization

## Open Questions (Resolved)

All technical decisions have been made. No open questions remain for Phase 1 implementation.

## Next Steps

1. Proceed to Phase 1: Create data-model.md
2. Generate API contracts (OpenAPI specification)
3. Create quickstart.md for local development
4. Update agent context with technology stack
5. Begin implementation with /sp.tasks
