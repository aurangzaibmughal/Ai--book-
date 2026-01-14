# Manual Testing Checklist for RAG Chatbot

## Pre-Testing Setup

- [ ] Backend deployed and accessible
- [ ] Frontend deployed and accessible
- [ ] Environment variables configured
- [ ] Database migrations run
- [ ] Data pipeline executed (textbook content ingested)
- [ ] Qdrant collection created with embeddings

## Backend API Tests

### Health Check
- [ ] `GET /health` returns 200 OK
- [ ] Response includes `status: "healthy"`
- [ ] Response includes service checks (database, vector_store, llm)

### API Documentation
- [ ] `/docs` loads Swagger UI
- [ ] `/redoc` loads ReDoc UI
- [ ] All endpoints documented
- [ ] Request/response schemas visible

### Chat Endpoint - Full Book Mode
- [ ] `POST /v1/chat` with new session (session_id: null)
  - Request: `{"session_id": null, "question": "What is ROS 2?", "selected_text": null, "language": "en"}`
  - [ ] Returns 200 OK
  - [ ] Response includes `session_id`
  - [ ] Response includes `message_id`
  - [ ] Response includes `answer` (non-empty)
  - [ ] Response includes `sources` array (at least 1 source)
  - [ ] Response includes `mode: "full_book"`
  - [ ] Response includes `processing_time_ms` (< 3000ms)
  - [ ] Sources include `chapter_name`, `section_title`, `page_url`, `relevance_score`

- [ ] `POST /v1/chat` with existing session
  - Request: `{"session_id": "<session_id_from_above>", "question": "Tell me more about nodes", "selected_text": null, "language": "en"}`
  - [ ] Returns 200 OK
  - [ ] Same `session_id` returned
  - [ ] New `message_id` returned
  - [ ] Answer relates to previous context

### Chat Endpoint - Selected Text Mode
- [ ] `POST /v1/chat` with selected text
  - Request: `{"session_id": null, "question": "Explain this in simpler terms", "selected_text": "URDF is an XML format for representing a robot model.", "language": "en"}`
  - [ ] Returns 200 OK
  - [ ] Response includes `mode: "selected_text"`
  - [ ] Answer references the selected text
  - [ ] Sources array is empty (no RAG in selected text mode)

### Chat Endpoint - No Sources Found
- [ ] `POST /v1/chat` with question not in textbook
  - Request: `{"session_id": null, "question": "What is quantum computing?", "selected_text": null, "language": "en"}`
  - [ ] Returns 200 OK
  - [ ] Answer indicates no information found
  - [ ] Sources array is empty

### Chat Endpoint - Validation Errors
- [ ] Empty question
  - Request: `{"session_id": null, "question": "", "selected_text": null, "language": "en"}`
  - [ ] Returns 422 Unprocessable Entity
  - [ ] Error message indicates validation failure

- [ ] Question too long (> 1000 characters)
  - Request: `{"session_id": null, "question": "x" * 1001, "selected_text": null, "language": "en"}`
  - [ ] Returns 422 Unprocessable Entity

- [ ] Invalid session ID
  - Request: `{"session_id": "invalid-uuid", "question": "Test", "selected_text": null, "language": "en"}`
  - [ ] Returns 404 Not Found or 400 Bad Request

### Chat History Endpoint
- [ ] `GET /v1/chat/history?user_id=<uuid>&limit=10&offset=0`
  - [ ] Returns 200 OK
  - [ ] Response includes `sessions` array
  - [ ] Each session has `id`, `created_at`, `updated_at`, `is_active`

### Rate Limiting
- [ ] Send 61 requests rapidly
  - [ ] At least one request returns 429 Too Many Requests

### CORS
- [ ] Request from allowed origin (Vercel domain)
  - [ ] Response includes `Access-Control-Allow-Origin` header
- [ ] Request from disallowed origin
  - [ ] Request blocked or CORS error

## Frontend Tests

### Chat Button
- [ ] Button appears in bottom-right corner
- [ ] Button has chat icon
- [ ] Button is visible on all pages
- [ ] Hover effect works (scale up)
- [ ] Click opens chat window

### Chat Button - Selected Text Badge
- [ ] Select text on page
- [ ] Badge appears on button (shows "1")
- [ ] Badge disappears when selection cleared

### Chat Window - Initial State
- [ ] Window opens when button clicked
- [ ] Header shows "AI Textbook Assistant"
- [ ] Welcome message displayed
- [ ] Welcome tips visible
- [ ] Input field is empty
- [ ] Send button is disabled (no text)

### Chat Window - Sending Messages
- [ ] Type question: "What is ROS 2?"
- [ ] Character count updates
- [ ] Send button becomes enabled
- [ ] Press Enter sends message
- [ ] User message appears in chat
- [ ] Loading indicator appears ("AI is thinking...")
- [ ] Assistant response appears after ~2 seconds
- [ ] Response includes answer text
- [ ] Response includes source citations
- [ ] Source citations are clickable links
- [ ] Clicking source opens new tab to chapter

### Chat Window - Selected Text Mode
- [ ] Select text on page
- [ ] Open chat window
- [ ] Selected text preview appears (yellow box)
- [ ] Type question about selected text
- [ ] Send message
- [ ] Response references selected text
- [ ] Mode badge shows "📝 Selected Text"
- [ ] No sources displayed (selected text mode)
- [ ] Click "X" to clear selected text
- [ ] Selected text preview disappears

### Chat Window - Session Persistence
- [ ] Send multiple messages
- [ ] Close chat window
- [ ] Refresh page
- [ ] Open chat window
- [ ] Previous messages still visible
- [ ] Session ID persisted in localStorage

### Chat Window - Clear History
- [ ] Click trash icon in header
- [ ] Confirm dialog appears
- [ ] Click OK
- [ ] All messages cleared
- [ ] Welcome message reappears
- [ ] localStorage cleared

### Chat Window - Minimize/Close
- [ ] Click minimize button
- [ ] Window closes
- [ ] Button still visible
- [ ] Click button again
- [ ] Window reopens with history intact

### Chat Window - Error Handling
- [ ] Stop backend server
- [ ] Send message
- [ ] Error message appears (red box)
- [ ] Error message is user-friendly

### Responsive Design - Mobile (375px)
- [ ] Open on mobile device or resize browser to 375px
- [ ] Chat button visible and clickable
- [ ] Chat window takes full screen
- [ ] Messages readable
- [ ] Input field usable
- [ ] Send button accessible
- [ ] Sources display correctly
- [ ] No horizontal scroll

### Responsive Design - Tablet (768px)
- [ ] Open on tablet or resize to 768px
- [ ] Chat window sized appropriately
- [ ] All features functional
- [ ] Layout looks good

### Responsive Design - Desktop (1024px+)
- [ ] Chat window positioned bottom-right
- [ ] Width ~400px
- [ ] Height ~600px
- [ ] Doesn't obstruct content
- [ ] All features functional

## Integration Tests

### End-to-End Flow
- [ ] Open textbook page
- [ ] Click chat button
- [ ] Ask: "What is ROS 2?"
- [ ] Receive answer with sources
- [ ] Click source link
- [ ] Verify navigates to correct chapter
- [ ] Go back to original page
- [ ] Chat window still open with history
- [ ] Ask follow-up: "Tell me more about nodes"
- [ ] Receive contextual answer
- [ ] Close chat window
- [ ] Refresh page
- [ ] Open chat window
- [ ] History persisted

### Selected Text Flow
- [ ] Select paragraph about URDF
- [ ] Badge appears on chat button
- [ ] Open chat window
- [ ] Selected text preview visible
- [ ] Ask: "Explain this in simpler terms"
- [ ] Receive focused answer
- [ ] Answer references selected text
- [ ] No sources shown
- [ ] Clear selection
- [ ] Ask general question
- [ ] Switches to full-book mode
- [ ] Sources appear

### Multi-Session Flow
- [ ] Create session 1, ask questions
- [ ] Note session ID in localStorage
- [ ] Clear history
- [ ] Create session 2, ask different questions
- [ ] Note new session ID
- [ ] Verify session IDs are different
- [ ] Verify each session independent

## Performance Tests

### Response Time
- [ ] Ask 10 different questions
- [ ] Record processing_time_ms for each
- [ ] Verify 95% under 2000ms
- [ ] Average should be ~1000-1500ms

### Concurrent Users
- [ ] Open 5 browser tabs
- [ ] Send questions simultaneously
- [ ] All receive responses
- [ ] No errors or timeouts

### Large Conversations
- [ ] Send 20 messages in one session
- [ ] Verify all messages display
- [ ] Scroll works smoothly
- [ ] No performance degradation

## Security Tests

### Input Validation
- [ ] Try XSS: `<script>alert('xss')</script>`
  - [ ] Input sanitized, no script execution
- [ ] Try SQL injection: `'; DROP TABLE chat_sessions; --`
  - [ ] Input handled safely, no database error
- [ ] Try very long input (10,000 characters)
  - [ ] Rejected with validation error

### API Security
- [ ] Try accessing API without CORS headers
  - [ ] Request blocked
- [ ] Try sending 100 requests rapidly
  - [ ] Rate limiting kicks in
- [ ] Try invalid authentication (if implemented)
  - [ ] Returns 401 Unauthorized

## Browser Compatibility

- [ ] Chrome (latest)
- [ ] Firefox (latest)
- [ ] Safari (latest)
- [ ] Edge (latest)
- [ ] Mobile Safari (iOS)
- [ ] Mobile Chrome (Android)

## Accessibility

- [ ] Tab navigation works
- [ ] Chat button has aria-label
- [ ] Screen reader can read messages
- [ ] Keyboard shortcuts work (Enter to send)
- [ ] Focus indicators visible

## Edge Cases

- [ ] Ask question in different language (not English/Urdu)
  - [ ] System handles gracefully
- [ ] Send empty message (only whitespace)
  - [ ] Validation prevents sending
- [ ] Select very long text (5000+ characters)
  - [ ] Validation prevents or truncates
- [ ] Network interruption during request
  - [ ] Error message displayed
  - [ ] Can retry
- [ ] Backend returns 500 error
  - [ ] User-friendly error message
  - [ ] No crash

## Post-Deployment Verification

- [ ] Backend health check passes
- [ ] Frontend loads without errors
- [ ] API documentation accessible
- [ ] Database connections working
- [ ] Qdrant connections working
- [ ] OpenAI API calls working
- [ ] Logs show no errors
- [ ] Monitoring dashboards show healthy metrics

## Sign-Off

- [ ] All critical tests passed
- [ ] Known issues documented
- [ ] Performance acceptable
- [ ] Security verified
- [ ] Ready for production use

**Tested by:** _______________
**Date:** _______________
**Environment:** _______________
**Notes:** _______________
