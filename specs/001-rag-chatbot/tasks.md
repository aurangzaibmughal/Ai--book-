---

description: "Task list for RAG Chatbot Integration implementation"
---

# Tasks: RAG Chatbot Integration

**Input**: Design documents from `/specs/001-rag-chatbot/`
**Prerequisites**: plan.md (required), spec.md (required), data-model.md, contracts/, research.md, quickstart.md

**Tests**: Tests are REQUIRED per constitution (80% coverage minimum). Unit tests for all services, integration tests for all endpoints.

**Organization**: Tasks are grouped by user story to enable independent implementation and testing of each story.

## Format: `[ID] [P?] [Story] Description`

- **[P]**: Can run in parallel (different files, no dependencies)
- **[Story]**: Which user story this task belongs to (e.g., US1, US2, US3, US4)
- Include exact file paths in descriptions

## Path Conventions

- **Web application**: `backend/src/`, `backend/tests/`, `frontend/src/`
- Backend paths shown below - adjust based on plan.md structure

---

## Phase 1: Setup (Shared Infrastructure)

**Purpose**: Project initialization and basic structure

- [x] T001 Create backend project structure per implementation plan (backend/src/, backend/tests/)
- [x] T002 Initialize Python project with requirements.txt (FastAPI 0.104+, OpenAI 1.3+, Qdrant 1.7+, SQLAlchemy 2.0+, Pydantic 2.0+, pytest 7.0+)
- [x] T003 [P] Create pyproject.toml with black, flake8, pylint, mypy configuration
- [x] T004 [P] Create .env.example with environment variable template (OPENAI_API_KEY, QDRANT_URL, DATABASE_URL, etc.)
- [x] T005 [P] Create .gitignore for Python project (.env, venv/, __pycache__, .pytest_cache)
- [x] T006 [P] Create frontend project structure (frontend/src/components/)
- [x] T007 [P] Create Dockerfile for backend containerization

---

## Phase 2: Foundational (Blocking Prerequisites)

**Purpose**: Core infrastructure that MUST be complete before ANY user story can be implemented

**⚠️ CRITICAL**: No user story work can begin until this phase is complete

- [x] T008 Create core configuration module in backend/src/core/config.py (environment variables, settings)
- [x] T009 [P] Create custom exception hierarchy in backend/src/core/exceptions.py (VectorSearchError, LLMError, DatabaseError)
- [x] T010 [P] Create __init__.py files for all backend/src/ subdirectories
- [x] T011 Setup Neon Postgres database schema (chat_sessions, chat_messages tables) using Alembic migrations
- [x] T012 [P] Setup Qdrant Cloud collection (textbook_chunks, 1536 dimensions, cosine similarity)
- [x] T013 [P] Create CORS middleware in backend/src/api/middleware/cors.py (allow Vercel origins)
- [x] T014 [P] Create rate limiting middleware in backend/src/api/middleware/rate_limit.py (60 req/min per IP)
- [x] T015 Create FastAPI application entry point in backend/src/main.py (app initialization, middleware, routers)
- [x] T016 [P] Create health check router in backend/src/api/routers/health.py (GET /health endpoint)
- [x] T017 [P] Create pytest configuration in backend/tests/conftest.py (fixtures, test database, mock services)

**Checkpoint**: Foundation ready - user story implementation can now begin in parallel

---

## Phase 3: User Story 1 - Ask Questions About Book Content (Priority: P1) 🎯 MVP

**Goal**: Students can ask questions about textbook content and receive accurate answers with source citations

**Independent Test**: Open textbook, click chat button, ask "What is ROS 2?", receive answer with chapter citations within 2 seconds

### Tests for User Story 1 (REQUIRED per constitution) ⚠️

> **NOTE: Write these tests FIRST, ensure they FAIL before implementation**

- [ ] T018 [P] [US1] Unit test for QdrantService.search_similar_chunks in backend/tests/unit/test_qdrant_service.py
- [ ] T019 [P] [US1] Unit test for OpenAIService.generate_embedding in backend/tests/unit/test_openai_service.py
- [ ] T020 [P] [US1] Unit test for OpenAIService.generate_response in backend/tests/unit/test_openai_service.py
- [ ] T021 [P] [US1] Unit test for NeonService.create_session in backend/tests/unit/test_neon_service.py
- [ ] T022 [P] [US1] Unit test for NeonService.create_message in backend/tests/unit/test_neon_service.py
- [ ] T023 [P] [US1] Integration test for POST /chat endpoint (new session) in backend/tests/integration/test_chat_endpoints.py
- [ ] T024 [P] [US1] Integration test for POST /chat endpoint (existing session) in backend/tests/integration/test_chat_endpoints.py
- [ ] T025 [P] [US1] Integration test for POST /chat endpoint (no sources found) in backend/tests/integration/test_chat_endpoints.py
- [ ] T026 [P] [US1] Integration test for GET /health endpoint in backend/tests/integration/test_health_endpoint.py

### Implementation for User Story 1

**Models (Pydantic)**

- [ ] T027 [P] [US1] Create ChatMessage model in backend/src/models/chat.py (id, session_id, role, content, mode, sources, created_at)
- [ ] T028 [P] [US1] Create ChatSession model in backend/src/models/chat.py (id, user_id, messages, created_at, updated_at, is_active)
- [ ] T029 [P] [US1] Create DocumentChunk model in backend/src/models/document.py (id, content, chapter_name, section_title, page_url, embedding, token_count)
- [ ] T030 [P] [US1] Create SourceCitation model in backend/src/models/document.py (chunk_id, chapter_name, section_title, page_url, relevance_score, excerpt)
- [ ] T031 [P] [US1] Create ChatRequest model in backend/src/models/chat.py (session_id, question, selected_text, language)
- [ ] T032 [P] [US1] Create ChatResponse model in backend/src/models/chat.py (session_id, message_id, answer, sources, mode, processing_time_ms)
- [ ] T033 [P] [US1] Create ErrorResponse model in backend/src/models/chat.py (error_code, message, details, timestamp)

**Database Models (SQLAlchemy)**

- [ ] T034 [US1] Create ChatSession SQLAlchemy model in backend/src/models/chat.py (async engine, table definition)
- [ ] T035 [US1] Create ChatMessage SQLAlchemy model in backend/src/models/chat.py (async engine, foreign key to sessions)

**Services (Business Logic)**

- [ ] T036 [US1] Implement QdrantService in backend/src/services/qdrant_service.py (connect, search_similar_chunks, store_chunks methods)
- [ ] T037 [US1] Implement OpenAIService in backend/src/services/openai_service.py (generate_embedding, generate_response methods)
- [ ] T038 [US1] Implement NeonService in backend/src/services/neon_service.py (create_session, get_session, create_message, get_messages methods)

**API Endpoints**

- [ ] T039 [US1] Implement POST /chat endpoint in backend/src/api/routers/chat.py (full-book RAG mode, vector search, LLM response, source citations)
- [ ] T040 [US1] Add exception handlers to FastAPI app in backend/src/main.py (VectorSearchError, LLMError, DatabaseError → proper HTTP responses)
- [ ] T041 [US1] Register chat router in backend/src/main.py (include_router with /v1 prefix)

**Data Pipeline Scripts**

- [ ] T042 [P] [US1] Create markdown ingestion script in backend/src/scripts/ingest_docs.py (scan docs/, extract metadata, handle incremental updates)
- [ ] T043 [P] [US1] Create text chunking utility in backend/src/scripts/chunk_text.py (tiktoken, 512 tokens, 50 overlap, preserve markdown structure)
- [ ] T044 [US1] Create embedding generation script in backend/src/scripts/generate_embeddings.py (batch processing, retry logic, progress tracking)
- [ ] T045 [US1] Run data pipeline to ingest textbook content (execute ingest_docs.py, chunk_text.py, generate_embeddings.py)

**Frontend Components**

- [ ] T046 [P] [US1] Create ChatButton component in frontend/src/components/ChatButton.tsx (floating button, bottom-right corner, click handler)
- [ ] T047 [US1] Create ChatWindow component in frontend/src/components/ChatWindow.tsx (expandable window, message list, minimize/close handlers)
- [ ] T048 [P] [US1] Create ChatMessage component in frontend/src/components/ChatMessage.tsx (user/assistant messages, source citations with links, timestamps)
- [ ] T049 [P] [US1] Create ChatInput component in frontend/src/components/ChatInput.tsx (text input, send button, loading indicator, character count)
- [ ] T050 [US1] Integrate ChatButton into Docusaurus site (add to theme, ensure visibility on all pages)
- [ ] T051 [US1] Implement chat API client in frontend/src/components/ChatWindow.tsx (fetch POST /chat, handle responses, error handling)
- [ ] T052 [US1] Implement session management in frontend/src/components/ChatWindow.tsx (localStorage for session_id, message history)

**Testing & Validation**

- [ ] T053 [US1] Run unit tests and verify 80% coverage (pytest --cov=backend/src --cov-report=html)
- [ ] T054 [US1] Run integration tests and verify all endpoints pass (pytest backend/tests/integration/)
- [ ] T055 [US1] Run linting and type checking (black, flake8, pylint, mypy - zero errors)
- [ ] T056 [US1] Manual testing: Ask "What is ROS 2?" and verify answer with citations appears in <2 seconds
- [ ] T057 [US1] Manual testing: Verify chat works on desktop (1024px+), tablet (768px), mobile (375px)

**Checkpoint**: At this point, User Story 1 should be fully functional and testable independently. This is the MVP.

---

## Phase 4: User Story 2 - Ask Questions About Selected Text (Priority: P2)

**Goal**: Students can select text and ask clarifying questions about just that content

**Independent Test**: Select paragraph about "URDF modeling", ask "Explain this in simpler terms", receive focused response

### Tests for User Story 2 (REQUIRED per constitution) ⚠️

- [ ] T058 [P] [US2] Integration test for POST /chat/selected-text endpoint in backend/tests/integration/test_chat_endpoints.py
- [ ] T059 [P] [US2] Integration test for POST /chat/selected-text with missing selected_text (validation error) in backend/tests/integration/test_chat_endpoints.py

### Implementation for User Story 2

- [ ] T060 [US2] Implement POST /chat/selected-text endpoint in backend/src/api/routers/chat.py (context-based mode, no vector search, use selected_text directly)
- [ ] T061 [P] [US2] Add text selection detection to frontend in frontend/src/components/ChatButton.tsx (show badge when text selected)
- [ ] T062 [US2] Update ChatWindow to handle selected-text mode in frontend/src/components/ChatWindow.tsx (send selected_text with question, display mode indicator)
- [ ] T063 [US2] Update ChatInput to show selected text preview in frontend/src/components/ChatInput.tsx (display selected text, clear button)

**Testing & Validation**

- [ ] T064 [US2] Run integration tests for selected-text endpoint (pytest backend/tests/integration/test_chat_endpoints.py::test_selected_text)
- [ ] T065 [US2] Manual testing: Select text, ask question, verify response references selected content

**Checkpoint**: At this point, User Stories 1 AND 2 should both work independently

---

## Phase 5: User Story 3 - Persist Chat History (Priority: P3)

**Goal**: Returning students can review past conversations and continue learning

**Independent Test**: Log in, ask questions, close browser, return later, see previous conversations

### Tests for User Story 3 (REQUIRED per constitution) ⚠️

- [ ] T066 [P] [US3] Unit test for NeonService.get_session_history in backend/tests/unit/test_neon_service.py
- [ ] T067 [P] [US3] Integration test for chat history retrieval in backend/tests/integration/test_chat_endpoints.py

### Implementation for User Story 3

- [ ] T068 [US3] Implement NeonService.get_session_history in backend/src/services/neon_service.py (retrieve past sessions for user, pagination)
- [ ] T069 [US3] Implement GET /chat/history endpoint in backend/src/api/routers/chat.py (return list of past sessions with timestamps)
- [ ] T070 [P] [US3] Create ChatHistory component in frontend/src/components/ChatHistory.tsx (list of past sessions, click to load)
- [ ] T071 [US3] Update ChatWindow to show history panel in frontend/src/components/ChatWindow.tsx (toggle history view, load selected session)
- [ ] T072 [US3] Implement session persistence for authenticated users in frontend/src/components/ChatWindow.tsx (store user_id with session)

**Testing & Validation**

- [ ] T073 [US3] Run integration tests for chat history (pytest backend/tests/integration/test_chat_endpoints.py::test_history)
- [ ] T074 [US3] Manual testing: Create multiple sessions, verify history persists across browser sessions

**Checkpoint**: All user stories 1, 2, AND 3 should now work independently

---

## Phase 6: User Story 4 - Multilingual Support (Priority: P4)

**Goal**: Urdu-speaking students can ask questions and receive answers in Urdu

**Independent Test**: Switch to Urdu, ask "ROS 2 کیا ہے؟", receive answer in Urdu with RTL formatting

### Tests for User Story 4 (REQUIRED per constitution) ⚠️

- [ ] T075 [P] [US4] Unit test for language detection in backend/tests/unit/test_openai_service.py
- [ ] T076 [P] [US4] Integration test for Urdu language support in backend/tests/integration/test_chat_endpoints.py

### Implementation for User Story 4

- [ ] T077 [P] [US4] Create UserPreference model in backend/src/models/user.py (user_id, language, chat_history_enabled, personalization_enabled)
- [ ] T078 [US4] Create user_preferences table migration in backend/alembic/versions/ (SQLAlchemy migration)
- [ ] T079 [US4] Implement language detection in OpenAIService in backend/src/services/openai_service.py (detect language from question, set response language)
- [ ] T080 [US4] Update POST /chat endpoint to support language parameter in backend/src/api/routers/chat.py (pass language to OpenAI)
- [ ] T081 [P] [US4] Add RTL text support to ChatMessage component in frontend/src/components/ChatMessage.tsx (detect Urdu, apply RTL CSS)
- [ ] T082 [US4] Add language selector to ChatWindow in frontend/src/components/ChatWindow.tsx (dropdown for en/ur, persist preference)

**Testing & Validation**

- [ ] T083 [US4] Run integration tests for multilingual support (pytest backend/tests/integration/test_chat_endpoints.py::test_urdu)
- [ ] T084 [US4] Manual testing: Ask question in Urdu, verify response in Urdu with proper RTL formatting

**Checkpoint**: All user stories should now be independently functional

---

## Phase 7: Polish & Cross-Cutting Concerns

**Purpose**: Improvements that affect multiple user stories

- [ ] T085 [P] Create backend README.md with quick start, installation, usage, troubleshooting
- [ ] T086 [P] Create frontend README.md with integration guide and component documentation
- [ ] T087 [P] Create deployment guide in specs/001-rag-chatbot/deployment.md (Railway/Render setup, environment variables, monitoring)
- [ ] T088 [P] Add inline comments for complex logic in services (QdrantService, OpenAIService, NeonService)
- [ ] T089 Code cleanup and refactoring (remove unused imports, optimize queries, improve error messages)
- [ ] T090 [P] Performance optimization: Add connection pooling for Qdrant and Neon (max 5 connections for free tier)
- [ ] T091 [P] Performance optimization: Implement caching for frequent queries (optional, future enhancement)
- [ ] T092 [P] Security hardening: Add input sanitization for XSS prevention in backend/src/api/routers/chat.py
- [ ] T093 [P] Security hardening: Add SQL injection prevention validation (verify SQLAlchemy parameterized queries)
- [ ] T094 Run final test suite with coverage report (pytest --cov=backend/src --cov-report=html --cov-fail-under=80)
- [ ] T095 Run security scan (Dependabot, Snyk, or bandit for Python)
- [ ] T096 Verify OpenAPI/Swagger documentation at http://localhost:8000/docs
- [ ] T097 Run quickstart.md validation (follow guide from scratch, verify all steps work)

---

## Dependencies & Execution Order

### Phase Dependencies

- **Setup (Phase 1)**: No dependencies - can start immediately
- **Foundational (Phase 2)**: Depends on Setup completion - BLOCKS all user stories
- **User Stories (Phase 3-6)**: All depend on Foundational phase completion
  - User stories can then proceed in parallel (if staffed)
  - Or sequentially in priority order (P1 → P2 → P3 → P4)
- **Polish (Phase 7)**: Depends on all desired user stories being complete

### User Story Dependencies

- **User Story 1 (P1)**: Can start after Foundational (Phase 2) - No dependencies on other stories
- **User Story 2 (P2)**: Can start after Foundational (Phase 2) - Extends US1 but independently testable
- **User Story 3 (P3)**: Can start after Foundational (Phase 2) - Extends US1 but independently testable
- **User Story 4 (P4)**: Can start after Foundational (Phase 2) - Extends US1 but independently testable

### Within Each User Story

- Tests (REQUIRED) MUST be written and FAIL before implementation
- Models before services
- Services before endpoints
- Core implementation before integration
- Story complete before moving to next priority

### Parallel Opportunities

- All Setup tasks marked [P] can run in parallel
- All Foundational tasks marked [P] can run in parallel (within Phase 2)
- Once Foundational phase completes, all user stories can start in parallel (if team capacity allows)
- All tests for a user story marked [P] can run in parallel
- Models within a story marked [P] can run in parallel
- Different user stories can be worked on in parallel by different team members

---

## Parallel Example: User Story 1

```bash
# Launch all tests for User Story 1 together (REQUIRED per constitution):
Task T018: Unit test for QdrantService.search_similar_chunks
Task T019: Unit test for OpenAIService.generate_embedding
Task T020: Unit test for OpenAIService.generate_response
Task T021: Unit test for NeonService.create_session
Task T022: Unit test for NeonService.create_message
Task T023: Integration test for POST /chat (new session)
Task T024: Integration test for POST /chat (existing session)
Task T025: Integration test for POST /chat (no sources found)
Task T026: Integration test for GET /health

# Launch all Pydantic models for User Story 1 together:
Task T027: ChatMessage model
Task T028: ChatSession model
Task T029: DocumentChunk model
Task T030: SourceCitation model
Task T031: ChatRequest model
Task T032: ChatResponse model
Task T033: ErrorResponse model

# Launch all frontend components for User Story 1 together:
Task T046: ChatButton component
Task T048: ChatMessage component
Task T049: ChatInput component
```

---

## Implementation Strategy

### MVP First (User Story 1 Only)

1. Complete Phase 1: Setup
2. Complete Phase 2: Foundational (CRITICAL - blocks all stories)
3. Complete Phase 3: User Story 1 (T018-T057)
4. **STOP and VALIDATE**: Test User Story 1 independently
5. Deploy/demo if ready

**MVP Deliverable**: Students can ask questions about textbook content and receive accurate answers with source citations in <2 seconds. This is a complete, usable feature.

### Incremental Delivery

1. Complete Setup + Foundational → Foundation ready
2. Add User Story 1 → Test independently → Deploy/Demo (MVP!)
3. Add User Story 2 → Test independently → Deploy/Demo
4. Add User Story 3 → Test independently → Deploy/Demo
5. Add User Story 4 → Test independently → Deploy/Demo
6. Each story adds value without breaking previous stories

### Parallel Team Strategy

With multiple developers:

1. Team completes Setup + Foundational together
2. Once Foundational is done:
   - Developer A: User Story 1 (T018-T057)
   - Developer B: User Story 2 (T058-T065)
   - Developer C: User Story 3 (T066-T074)
   - Developer D: User Story 4 (T075-T084)
3. Stories complete and integrate independently

---

## Notes

- [P] tasks = different files, no dependencies
- [Story] label maps task to specific user story for traceability
- Each user story should be independently completable and testable
- Tests are REQUIRED per constitution (80% coverage minimum)
- Verify tests fail before implementing (TDD approach)
- Commit after each task or logical group
- Stop at any checkpoint to validate story independently
- Avoid: vague tasks, same file conflicts, cross-story dependencies that break independence
