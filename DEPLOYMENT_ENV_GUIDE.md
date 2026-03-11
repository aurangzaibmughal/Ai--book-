# 🚀 Production Deployment Guide

## Environment Variables Setup

### 1. Cohere API Key

**Get your API key:**
1. Visit [Cohere Dashboard](https://dashboard.cohere.com/api-keys)
2. Sign in or create account
3. Click "Create API Key"
4. Copy the key

**Set environment variable:**
```bash
# Linux/Mac
export COHERE_API_KEY="your_cohere_api_key_here"

# Windows (PowerShell)
$env:COHERE_API_KEY="your_cohere_api_key_here"

# Windows (Command Prompt)
set COHERE_API_KEY=your_cohere_api_key_here
```

### 2. Qdrant Vector Database

#### Option A: Local Qdrant (Development)
```bash
# Run Qdrant with Docker
docker run -d --name qdrant \
  -p 6333:6333 \
  -p 6334:6334 \
  -v qdrant_storage:/qdrant/storage \
  qdrant/qdrant

# Environment variables
QDRANT_URL=http://localhost:6333
QDRANT_API_KEY=
QDRANT_COLLECTION=textbook_embeddings
```

#### Option B: Qdrant Cloud (Production)
1. Visit [Qdrant Cloud](https://cloud.qdrant.io/)
2. Create cluster
3. Get API key and URL from dashboard
4. Set environment variables:

```bash
QDRANT_URL=https://your-cluster-id.aws.cloud.qdrant.io:6333
QDRANT_API_KEY=your_qdrant_cloud_api_key
QDRANT_COLLECTION=textbook_embeddings
```

### 3. PostgreSQL Database

#### Option A: Neon (Recommended for Production)
1. Visit [Neon](https://neon.tech/)
2. Create project
3. Copy connection string
4. Set environment variable:

```bash
DATABASE_URL=postgresql://user:password@ep-xxx.region.aws.neon.tech/dbname?sslmode=require
```

#### Option B: Self-hosted PostgreSQL
```bash
DATABASE_URL=postgresql://username:password@localhost:5432/chatbot_db
```

### 4. Complete .env File (Production)

Create `.env` file in `backend/` directory:

```bash
# Cohere
COHERE_API_KEY=your_actual_cohere_key_here

# Qdrant Cloud
QDRANT_URL=https://your-cluster.qdrant.io:6333
QDRANT_API_KEY=your_actual_qdrant_key_here
QDRANT_COLLECTION=textbook_embeddings

# Neon Postgres
DATABASE_URL=postgresql://user:pass@ep-xxx.region.aws.neon.tech/dbname?sslmode=require

# Application
ENVIRONMENT=production
LOG_LEVEL=INFO
CORS_ORIGINS=https://your-domain.com
RATE_LIMIT_PER_HOUR=100

# Search
SIMILARITY_THRESHOLD=0.3
MAX_CONTEXT_CHUNKS=3
```

## Deployment Steps

### 1. Backend Deployment

#### Deploy to Railway
```bash
# Install Railway CLI
npm install -g @railway/cli

# Login
railway login

# Initialize project
railway init

# Add environment variables
railway variables set COHERE_API_KEY=your_key
railway variables set QDRANT_URL=your_url
railway variables set QDRANT_API_KEY=your_key
railway variables set DATABASE_URL=your_url

# Deploy
railway up
```

#### Deploy to Render
```bash
# Install Render CLI
npm install -g @render-cloud/cli

# Login
render login

# Create service
render service create --name chatbot-backend

# Set environment variables
render env set COHERE_API_KEY=your_key
render env set QDRANT_URL=your_url
# ... etc

# Deploy
render deploy
```

#### Deploy with Docker
```bash
# Build Docker image
cd backend
docker build -t chatbot-backend .

# Run container
docker run -d \
  -p 8000:8000 \
  -e COHERE_API_KEY=your_key \
  -e QDRANT_URL=your_url \
  -e QDRANT_API_KEY=your_key \
  -e DATABASE_URL=your_url \
  --name chatbot \
  chatbot-backend
```

### 2. Frontend Deployment

#### Deploy to Vercel
```bash
# Install Vercel CLI
npm install -g vercel

# Login
vercel login

# Deploy
cd frontend
vercel --prod

# Set environment variables in Vercel dashboard
# REACT_APP_CHATBOT_API_URL=https://your-backend-url.com/v1/chat
```

#### Deploy to GitHub Pages
```bash
# Update docusaurus.config.js
const config = {
  url: 'https://aurangzaibmughal.github.io',
  baseUrl: '/Ai--book-/',
  organizationName: 'aurangzaibmughal',
  projectName: 'Ai--book-',
};

# Build and deploy
npm run build
npm run deploy
```

### 3. Initialize Database

After deployment, run setup scripts:

```bash
# Setup Qdrant collection
python scripts/setup_qdrant.py

# Setup Postgres tables
python scripts/setup_postgres.py

# Ingest textbook content
python scripts/ingest_content.py
```

## Security Best Practices

### 1. Never Commit Secrets
```bash
# Add to .gitignore
.env
.env.*
!.env.example

# Verify before commit
git status
git diff --cached
```

### 2. Use Secret Management

#### Railway
```bash
railway variables set COHERE_API_KEY=your_key --secret
```

#### Vercel
```bash
vercel env add COHERE_API_KEY secret
```

#### GitHub Actions
```yaml
env:
  COHERE_API_KEY: ${{ secrets.COHERE_API_KEY }}
```

### 3. Enable HTTPS
- Use SSL certificates (Let's Encrypt)
- Force HTTPS redirects
- Update CORS origins to HTTPS only

### 4. Rate Limiting
```python
# Already configured in backend
RATE_LIMIT_PER_HOUR=100
```

## Monitoring

### Health Check Endpoint
```bash
curl https://your-backend.com/v1/health
```

Expected response:
```json
{
  "status": "healthy",
  "checks": {
    "cohere": true,
    "qdrant": true,
    "postgres": true
  },
  "timestamp": "2026-03-11T00:00:00Z"
}
```

### Logs
```bash
# Railway
railway logs

# Docker
docker logs chatbot

# Render
render logs
```

## Troubleshooting

### Issue: API Key Errors
```bash
# Verify keys are set
echo $COHERE_API_KEY

# Test Cohere connection
python -c "import cohere; co = cohere.Client('your_key'); print(co.embed(texts=['test']))"
```

### Issue: Qdrant Connection
```bash
# Check Qdrant status
curl http://localhost:6333/

# Test collection
python -c "from qdrant_client import QdrantClient; c = QdrantClient(url='your_url'); print(c.get_collections())"
```

### Issue: Database Connection
```bash
# Test Postgres connection
psql $DATABASE_URL -c "SELECT 1"
```

## Cost Optimization

### Cohere
- Free tier: 100 requests/hour
- Production plan: $0.03 per 1K tokens
- Optimize: Use smaller context (3 chunks instead of 5)

### Qdrant
- Self-hosted: Free (your server cost)
- Cloud: Starting at $9/month
- Optimize: Use appropriate vector size (1024 for Cohere)

### Database
- Neon: Free tier available
- Optimize: Use connection pooling

## Support

For issues:
- GitHub Issues: https://github.com/aurangzaibmughal/Ai--book-/issues
- Documentation: https://aurangzaibmughal.github.io/Ai--book-/

---

**Last Updated:** 2026-03-11
**Version:** 1.0.0
