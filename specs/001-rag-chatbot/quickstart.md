# Quickstart Guide: RAG Chatbot Integration

**Feature**: RAG Chatbot Integration
**Branch**: 001-rag-chatbot
**Date**: 2026-01-14

## Overview

This guide helps you set up and run the RAG chatbot locally for development and testing. Follow these steps to get the backend API and frontend components running on your machine.

## Prerequisites

### Required Software

- **Python 3.11+** - Backend runtime
- **Node.js 18.0+** - Frontend (Docusaurus)
- **Git 2.0+** - Version control
- **Docker** (optional) - Containerized deployment

### Required Accounts

- **OpenAI API** - For GPT-4 and embeddings ([platform.openai.com](https://platform.openai.com))
- **Qdrant Cloud** - For vector storage ([cloud.qdrant.io](https://cloud.qdrant.io))
- **Neon** - For PostgreSQL database ([neon.tech](https://neon.tech))

### System Requirements

- **OS**: Ubuntu 22.04 LTS, macOS 12+, or Windows 10+ with WSL2
- **RAM**: 4GB minimum, 8GB recommended
- **Disk**: 2GB free space

## Quick Start (5 minutes)

### 1. Clone Repository

```bash
git clone https://github.com/your-username/ai-book.git
cd ai-book
git checkout 001-rag-chatbot
```

### 2. Backend Setup

```bash
# Navigate to backend directory
cd backend

# Create virtual environment
python3.11 -m venv venv
source venv/bin/activate  # On Windows: venv\Scripts\activate

# Install dependencies
pip install -r requirements.txt

# Copy environment template
cp .env.example .env

# Edit .env with your API keys (see Configuration section below)
nano .env  # or use your preferred editor
```

### 3. Configure Environment Variables

Edit `backend/.env` with your credentials:

```bash
# OpenAI Configuration
OPENAI_API_KEY=sk-your-openai-api-key-here
OPENAI_MODEL=gpt-4
OPENAI_EMBEDDING_MODEL=text-embedding-ada-002

# Qdrant Configuration
QDRANT_URL=https://your-cluster.qdrant.io
QDRANT_API_KEY=your-qdrant-api-key-here
QDRANT_COLLECTION_NAME=textbook_chunks

# Neon Configuration
DATABASE_URL=postgresql://user:password@your-neon-host.neon.tech/dbname?sslmode=require

# API Configuration
API_HOST=0.0.0.0
API_PORT=8000
API_RELOAD=true  # Set to false in production
CORS_ORIGINS=http://localhost:3000,https://your-site.vercel.app

# Rate Limiting
RATE_LIMIT_PER_MINUTE=60

# Logging
LOG_LEVEL=INFO  # DEBUG for development, INFO for production
```

### 4. Initialize Database

```bash
# Run database migrations
python -m alembic upgrade head

# Verify database connection
python -c "from src.services.neon_service import NeonService; print('Database connected!')"
```

### 5. Ingest Textbook Content

```bash
# Run ingestion script (one-time setup)
python src/scripts/ingest_docs.py --docs-dir ../docs --batch-size 100

# Expected output:
# Processing 50 markdown files...
# Generated 2,450 chunks
# Creating embeddings (batch 1/25)...
# Stored 2,450 chunks in Qdrant
# Ingestion complete in 8m 32s
```

### 6. Start Backend Server

```bash
# Start FastAPI server
python -m uvicorn src.main:app --reload --host 0.0.0.0 --port 8000

# Server should start at http://localhost:8000
# API docs available at http://localhost:8000/docs
```

### 7. Test Backend API

Open a new terminal and test the health endpoint:

```bash
curl http://localhost:8000/v1/health

# Expected response:
# {
#   "status": "healthy",
#   "timestamp": "2026-01-14T10:35:00Z",
#   "version": "1.0.0",
#   "dependencies": {
#     "qdrant": "connected",
#     "neon": "connected",
#     "openai": "connected"
#   }
# }
```

Test the chat endpoint:

```bash
curl -X POST http://localhost:8000/v1/chat \
  -H "Content-Type: application/json" \
  -d '{
    "session_id": null,
    "question": "What is ROS 2?",
    "selected_text": null,
    "language": "en"
  }'

# Expected response (truncated):
# {
#   "session_id": "660e8400-e29b-41d4-a716-446655440001",
#   "message_id": "550e8400-e29b-41d4-a716-446655440000",
#   "answer": "ROS 2 (Robot Operating System 2) is...",
#   "sources": [...],
#   "mode": "full_book",
#   "processing_time_ms": 1450
# }
```

### 8. Frontend Setup

Open a new terminal:

```bash
# Navigate to project root
cd ai-book

# Install dependencies
npm install

# Start Docusaurus development server
npm start

# Site should open at http://localhost:3000
```

### 9. Verify Integration

1. Open http://localhost:3000 in your browser
2. Look for the floating chat button in the bottom-right corner
3. Click the button to open the chat window
4. Type "What is ROS 2?" and press send
5. Verify you receive an answer with source citations

## Development Workflow

### Running Tests

```bash
# Backend tests
cd backend

# Run all tests
pytest

# Run with coverage
pytest --cov=src --cov-report=html

# Run specific test file
pytest tests/unit/test_qdrant_service.py

# Run integration tests only
pytest tests/integration/

# View coverage report
open htmlcov/index.html  # On macOS
# or
xdg-open htmlcov/index.html  # On Linux
```

### Code Quality Checks

```bash
# Format code with Black
black src/ tests/

# Lint with flake8
flake8 src/ tests/

# Type check with mypy
mypy src/

# Run all checks
black src/ tests/ && flake8 src/ tests/ && mypy src/ && pytest
```

### Database Migrations

```bash
# Create new migration
alembic revision --autogenerate -m "Add user_preferences table"

# Apply migrations
alembic upgrade head

# Rollback one migration
alembic downgrade -1

# View migration history
alembic history
```

### Updating Embeddings

```bash
# Incremental update (only new/modified files)
python src/scripts/ingest_docs.py --docs-dir ../docs --incremental

# Full re-ingestion (deletes existing data)
python src/scripts/ingest_docs.py --docs-dir ../docs --full-refresh

# Dry run (preview changes without writing)
python src/scripts/ingest_docs.py --docs-dir ../docs --dry-run
```

## Troubleshooting

### Backend Issues

**Problem**: `ModuleNotFoundError: No module named 'src'`

**Solution**: Ensure you're in the backend directory and virtual environment is activated:
```bash
cd backend
source venv/bin/activate
python -m uvicorn src.main:app --reload
```

**Problem**: `Connection refused` when connecting to Qdrant/Neon

**Solution**: Verify your API keys and URLs in `.env`:
```bash
# Test Qdrant connection
python -c "from qdrant_client import QdrantClient; client = QdrantClient(url='YOUR_URL', api_key='YOUR_KEY'); print(client.get_collections())"

# Test Neon connection
python -c "import asyncpg; import asyncio; asyncio.run(asyncpg.connect('YOUR_DATABASE_URL'))"
```

**Problem**: `Rate limit exceeded` from OpenAI

**Solution**: Reduce batch size in ingestion script:
```bash
python src/scripts/ingest_docs.py --docs-dir ../docs --batch-size 50
```

### Frontend Issues

**Problem**: Chat button not appearing

**Solution**: Verify backend is running and CORS is configured:
```bash
# Check backend health
curl http://localhost:8000/v1/health

# Verify CORS_ORIGINS in .env includes http://localhost:3000
```

**Problem**: `Network error` when sending messages

**Solution**: Check browser console for CORS errors. Update `backend/.env`:
```bash
CORS_ORIGINS=http://localhost:3000,http://localhost:3001
```

### Database Issues

**Problem**: `relation "chat_sessions" does not exist`

**Solution**: Run database migrations:
```bash
cd backend
alembic upgrade head
```

**Problem**: `too many connections` error

**Solution**: Reduce connection pool size in `src/core/config.py`:
```python
DATABASE_POOL_SIZE = 3  # Reduced from 5
```

## Performance Optimization

### Local Development

- **Reduce embedding dimensions**: Use `text-embedding-3-small` (512 dimensions) instead of `text-ada-002` (1536 dimensions) for faster ingestion
- **Limit document chunks**: Test with a subset of chapters first
- **Use GPT-3.5-turbo**: Faster and cheaper for development (switch to GPT-4 for production)

### Production Deployment

- **Enable caching**: Cache embeddings and frequent queries
- **Use connection pooling**: Configure appropriate pool sizes for Qdrant and Neon
- **Monitor API usage**: Set up alerts for OpenAI API quota
- **Implement CDN**: Use Vercel Edge Network for frontend assets

## API Documentation

### Interactive API Docs

- **Swagger UI**: http://localhost:8000/docs
- **ReDoc**: http://localhost:8000/redoc
- **OpenAPI JSON**: http://localhost:8000/openapi.json

### Example Requests

See `specs/001-rag-chatbot/contracts/openapi.yaml` for complete API specification.

## Environment Variables Reference

| Variable | Required | Default | Description |
|----------|----------|---------|-------------|
| `OPENAI_API_KEY` | Yes | - | OpenAI API key |
| `OPENAI_MODEL` | No | `gpt-4` | LLM model for responses |
| `OPENAI_EMBEDDING_MODEL` | No | `text-embedding-ada-002` | Embedding model |
| `QDRANT_URL` | Yes | - | Qdrant Cloud URL |
| `QDRANT_API_KEY` | Yes | - | Qdrant API key |
| `QDRANT_COLLECTION_NAME` | No | `textbook_chunks` | Collection name |
| `DATABASE_URL` | Yes | - | Neon PostgreSQL connection string |
| `API_HOST` | No | `0.0.0.0` | API server host |
| `API_PORT` | No | `8000` | API server port |
| `API_RELOAD` | No | `false` | Auto-reload on code changes |
| `CORS_ORIGINS` | Yes | - | Comma-separated allowed origins |
| `RATE_LIMIT_PER_MINUTE` | No | `60` | Requests per minute per IP |
| `LOG_LEVEL` | No | `INFO` | Logging level (DEBUG/INFO/WARNING/ERROR) |

## Next Steps

1. **Implement User Stories**: Start with P1 (Ask Questions About Book Content)
2. **Write Tests**: Follow TDD approach (tests first, then implementation)
3. **Deploy to Staging**: Use Railway.app or Render.com free tier
4. **Monitor Performance**: Track response times and error rates
5. **Iterate**: Gather user feedback and improve

## Resources

- **Feature Specification**: `specs/001-rag-chatbot/spec.md`
- **Implementation Plan**: `specs/001-rag-chatbot/plan.md`
- **Data Model**: `specs/001-rag-chatbot/data-model.md`
- **API Contracts**: `specs/001-rag-chatbot/contracts/openapi.yaml`
- **Research**: `specs/001-rag-chatbot/research.md`

## Support

- **Issues**: https://github.com/your-username/ai-book/issues
- **Discussions**: https://github.com/your-username/ai-book/discussions
- **Documentation**: https://your-site.vercel.app/docs
