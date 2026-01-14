# Implementation Plan: RAG Chatbot Integration

**Branch**: `001-rag-chatbot` | **Date**: 2026-01-14 | **Spec**: [spec.md](./spec.md)
**Input**: Feature specification from `/specs/001-rag-chatbot/spec.md`

**Note**: This template is filled in by the `/sp.plan` command. See `.specify/templates/commands/plan.md` for the execution workflow.

## Summary

Build a RAG (Retrieval-Augmented Generation) chatbot that enables students to ask questions about Physical AI textbook content and receive accurate answers with source citations. The system supports two query modes: full-book RAG using vector search and selected-text context for focused explanations. The chatbot integrates seamlessly with the existing Docusaurus site, providing fast (<2 seconds) responses with chapter citations, while operating within free tier limits for Qdrant Cloud and Neon Postgres.

## Technical Context

**Language/Version**: Python 3.11+
**Primary Dependencies**: FastAPI 0.104+, OpenAI Python SDK 1.3+, Qdrant Client 1.7+, SQLAlchemy 2.0+, Pydantic 2.0+
**Storage**: Qdrant Cloud (vector embeddings), Neon Serverless Postgres (chat history)
**Testing**: pytest 7.0+, pytest-cov, pytest-asyncio
**Target Platform**: Linux server (Railway.app or Render.com free tier)
**Project Type**: web (backend API + frontend integration)
**Performance Goals**: <2 seconds response time for 95% of queries, 100 concurrent users
**Constraints**: <2s p95 latency, Qdrant free tier (1GB/100K vectors), Neon free tier (0.5GB/100h compute), rate limiting required
**Scale/Scope**: Educational platform serving students, ~50-100 textbook chapters, ~10K-50K document chunks

## Constitution Check

*GATE: Must pass before Phase 0 research. Re-check after Phase 1 design.*

### I. Code Quality ✅ PASS

- **Requirement**: Production-ready code with error handling, documentation, type hints, PEP 8
- **Compliance**:
  - All Python code will use type hints (Pydantic models, function signatures)
  - Docstrings required for all services and API endpoints
  - Error handling with custom exceptions and proper HTTP status codes
  - Black formatter + flake8 + pylint configured
  - mypy for type checking
- **Status**: PASS - Plan includes linting, type checking, and documentation requirements

### II. Architecture ✅ PASS

- **Requirement**: Microservices with FastAPI, separation of concerns, environment-based config
- **Compliance**:
  - Service layer: QdrantService, OpenAIService, NeonService (business logic)
  - API layer: FastAPI routers (HTTP handling only)
  - Models layer: Pydantic models (data validation)
  - Configuration via .env files (no hardcoded secrets)
  - RESTful API design (POST /chat, POST /chat/selected-text, GET /health)
- **Status**: PASS - Clear separation of concerns with service layer pattern

### III. Testing ✅ PASS

- **Requirement**: Unit tests for services, integration tests for endpoints, 80% coverage
- **Compliance**:
  - Unit tests for QdrantService, OpenAIService, NeonService
  - Integration tests for all API endpoints with success/error scenarios
  - pytest-cov for coverage measurement
  - CI/CD pipeline with test gates
- **Status**: PASS - Comprehensive testing strategy planned

### IV. User Experience ✅ PASS

- **Requirement**: <2s response time, clear errors, bilingual support (English + Urdu)
- **Compliance**:
  - 95th percentile response time target: <2 seconds
  - User-friendly error messages ("I couldn't find information...")
  - Bilingual support planned for P4 (Urdu translation)
  - Responsive design (375px+ mobile support)
  - Loading indicators for operations >500ms
- **Status**: PASS - Performance and UX requirements addressed

### V. Security ✅ PASS

- **Requirement**: No hardcoded secrets, input validation, rate limiting
- **Compliance**:
  - Environment variables for API keys (OpenAI, Qdrant, Neon)
  - Pydantic validation for all user input
  - Rate limiting middleware (slowapi or custom)
  - Input sanitization to prevent injection attacks
  - CORS configuration for frontend-backend communication
  - TLS 1.3+ for all external API calls
- **Status**: PASS - Security measures planned

### VI. Documentation ✅ PASS

- **Requirement**: README, API docs with examples, deployment guides
- **Compliance**:
  - README with quick start, installation, usage
  - OpenAPI/Swagger auto-generated from FastAPI
  - quickstart.md for local development
  - Deployment guide for Railway/Render + Vercel
  - Inline comments for complex logic
- **Status**: PASS - Documentation requirements covered

**Overall Gate Status**: ✅ PASS - All constitution principles satisfied

## Project Structure

### Documentation (this feature)

```text
specs/001-rag-chatbot/
├── plan.md              # This file (/sp.plan command output)
├── research.md          # Phase 0 output (/sp.plan command)
├── data-model.md        # Phase 1 output (/sp.plan command)
├── quickstart.md        # Phase 1 output (/sp.plan command)
├── contracts/           # Phase 1 output (/sp.plan command)
│   └── openapi.yaml     # API contract specification
└── tasks.md             # Phase 2 output (/sp.tasks command - NOT created by /sp.plan)
```

### Source Code (repository root)

```text
backend/
├── src/
│   ├── models/
│   │   ├── __init__.py
│   │   ├── chat.py           # ChatMessage, ChatSession Pydantic models
│   │   ├── document.py       # DocumentChunk, SourceCitation models
│   │   └── user.py           # UserPreference model (P4)
│   ├── services/
│   │   ├── __init__.py
│   │   ├── qdrant_service.py # Vector search operations
│   │   ├── openai_service.py # LLM responses and embeddings
│   │   └── neon_service.py   # Chat history persistence
│   ├── api/
│   │   ├── __init__.py
│   │   ├── routers/
│   │   │   ├── __init__.py
│   │   │   ├── chat.py       # Chat endpoints
│   │   │   └── health.py     # Health check endpoint
│   │   └── middleware/
│   │       ├── __init__.py
│   │       ├── rate_limit.py # Rate limiting
│   │       └── cors.py       # CORS configuration
│   ├── core/
│   │   ├── __init__.py
│   │   ├── config.py         # Environment configuration
│   │   └── exceptions.py     # Custom exceptions
│   ├── scripts/
│   │   ├── __init__.py
│   │   ├── ingest_docs.py    # Markdown ingestion
│   │   ├── chunk_text.py     # Text chunking with tiktoken
│   │   └── generate_embeddings.py # Batch embedding generation
│   └── main.py               # FastAPI application entry point
├── tests/
│   ├── unit/
│   │   ├── test_qdrant_service.py
│   │   ├── test_openai_service.py
│   │   └── test_neon_service.py
│   ├── integration/
│   │   ├── test_chat_endpoints.py
│   │   └── test_health_endpoint.py
│   └── conftest.py           # Pytest fixtures
├── .env.example              # Environment variable template
├── requirements.txt          # Python dependencies
├── pyproject.toml            # Project configuration (black, mypy, pytest)
├── Dockerfile                # Container configuration
└── README.md                 # Backend documentation

frontend/
├── src/
│   └── components/
│       ├── ChatButton.tsx    # Floating chat button
│       ├── ChatWindow.tsx    # Expandable chat interface
│       ├── ChatMessage.tsx   # Individual message component
│       └── ChatInput.tsx     # Message input with loading state
└── README.md                 # Frontend integration guide
```

**Structure Decision**: Web application structure selected due to separate backend API (FastAPI) and frontend integration (Docusaurus React components). Backend is independently deployable on Railway/Render, frontend components integrate into existing Vercel-deployed Docusaurus site. This separation enables independent scaling and deployment of backend services while maintaining frontend integration.

## Complexity Tracking

> **Fill ONLY if Constitution Check has violations that must be justified**

No violations - all constitution principles satisfied. No complexity justification required.
