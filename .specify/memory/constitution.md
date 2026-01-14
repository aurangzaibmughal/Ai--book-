<!--
Sync Impact Report:
- Version change: 2.0.0 → 3.0.0
- Rationale: MAJOR bump - Complete rewrite of principles for Physical AI & Humanoid Robotics textbook project
- Modified principles: All 6 principles redefined for production-ready educational platform
- Added sections: None (using standard template structure)
- Removed sections: None
- Templates requiring updates:
  ✅ .specify/templates/plan-template.md - Constitution Check section aligns with new principles
  ✅ .specify/templates/spec-template.md - Requirements structure supports new principles
  ✅ .specify/templates/tasks-template.md - Task categorization supports testing and quality principles
- Follow-up TODOs: None
-->

# Physical AI & Humanoid Robotics Textbook Constitution

## Core Principles

### I. Code Quality

All code examples and implementations MUST be production-ready with proper error handling, clear documentation, and type hints. Python code MUST follow PEP 8 standards.

**Non-negotiable rules:**
- Every function and class MUST include docstrings with parameter types and return values
- All code examples MUST be complete, runnable, and tested before publication
- Error handling MUST be explicit with clear error messages
- Type hints MUST be used for all function signatures
- Code MUST pass linting (flake8, pylint) with zero errors

**Rationale**: Educational content with broken or incomplete code examples damages learner trust and creates confusion. Production-ready code demonstrates best practices and prepares learners for real-world development.

### II. Architecture

System architecture MUST follow microservices patterns with FastAPI, clear separation of concerns (services, routers, models), and environment-based configuration.

**Non-negotiable rules:**
- Services MUST be independently deployable and testable
- Business logic MUST reside in service layer, NOT in routers
- Models MUST be separate from business logic
- Configuration MUST use environment variables (`.env` files), NEVER hardcoded values
- API endpoints MUST follow RESTful conventions
- Dependencies MUST be explicitly declared and version-pinned

**Rationale**: Clear architectural boundaries enable scalability, maintainability, and independent testing. Microservices architecture aligns with modern cloud-native practices that learners will encounter professionally.

### III. Testing

All service functions MUST have unit tests, all API endpoints MUST have integration tests, and code coverage MUST meet or exceed 80%.

**Non-negotiable rules:**
- Unit tests MUST be written for every service function
- Integration tests MUST cover all API endpoints with success and error scenarios
- Test coverage MUST be measured and reported (pytest-cov)
- Tests MUST run in CI/CD pipeline and block merges if failing
- Test data MUST be isolated and reproducible
- Minimum 80% code coverage MUST be maintained

**Rationale**: Comprehensive testing ensures code reliability, prevents regressions, and demonstrates quality assurance practices essential for production systems. Testing discipline is a core professional skill.

### IV. User Experience

System MUST deliver fast response times (under 2 seconds for chat interactions), clear error messages, and bilingual support (English + Urdu).

**Non-negotiable rules:**
- API response times MUST be under 2 seconds for 95th percentile
- Error messages MUST be user-friendly, actionable, and bilingual
- All user-facing text MUST support English and Urdu locales
- UI MUST be responsive and accessible (WCAG 2.1 Level AA)
- Loading states MUST be visible for operations exceeding 500ms
- Performance MUST be monitored and degradation MUST trigger alerts

**Rationale**: Fast, clear, and accessible experiences are fundamental to effective learning. Bilingual support ensures accessibility for Urdu-speaking learners. Performance directly impacts user satisfaction and engagement.

### V. Security

Security MUST be enforced through zero hardcoded secrets, input validation on all endpoints, and rate limiting on API calls.

**Non-negotiable rules:**
- Secrets MUST be stored in environment variables or secure vaults, NEVER in code
- All user input MUST be validated and sanitized before processing
- API endpoints MUST implement rate limiting to prevent abuse
- Authentication MUST use industry-standard protocols (OAuth 2.0, JWT)
- Sensitive data MUST be encrypted at rest and in transit (TLS 1.3+)
- Security vulnerabilities MUST be scanned (Dependabot, Snyk) and patched promptly

**Rationale**: Security breaches damage user trust and expose learners to risk. Security-first development practices are essential professional skills and protect the platform and its users.

### VI. Documentation

Documentation MUST be comprehensive, including README files, API documentation with examples, and deployment guides.

**Non-negotiable rules:**
- README MUST include quick start, installation, usage, and troubleshooting
- API endpoints MUST be documented with OpenAPI/Swagger specifications
- Code examples MUST include inline comments explaining key concepts
- Deployment guides MUST cover local, staging, and production environments
- Architecture decisions MUST be documented in ADRs (Architecture Decision Records)
- Documentation MUST be kept in sync with code changes

**Rationale**: Comprehensive documentation enables independent learning, reduces support burden, and demonstrates professional communication skills. Documentation is code for humans.

## Development Workflow

### Specification-Driven Development

All development MUST follow the SpecKitPlus methodology:

1. **Spec is Law**: All features MUST have approved specifications before implementation
2. **Structure First, Content Second**: Validate structure before generating content
3. **Deterministic Output**: Same specification MUST produce consistent results
4. **Module-Based Thinking**: Work within defined module boundaries with explicit dependencies

### Quality Gates

Before merging any code:

- [ ] All tests MUST pass (unit + integration)
- [ ] Code coverage MUST meet 80% minimum threshold
- [ ] Linting MUST pass with zero errors
- [ ] Security scan MUST show no high/critical vulnerabilities
- [ ] Documentation MUST be updated to reflect changes
- [ ] Performance benchmarks MUST not regress
- [ ] Code review MUST be approved by at least one maintainer

## Technology Standards

### Required Stack

- **Language**: Python 3.11+
- **Web Framework**: FastAPI 0.100+
- **Documentation**: Docusaurus 3.0+
- **Testing**: pytest 7.0+, pytest-cov
- **Linting**: flake8, pylint, black (formatter)
- **Type Checking**: mypy
- **Deployment**: Docker, GitHub Actions
- **Monitoring**: Prometheus, Grafana (production)

### Platform Requirements

- **OS**: Ubuntu 22.04 LTS (development and production)
- **Node.js**: 18.0+ (for Docusaurus)
- **Database**: PostgreSQL 15+ (if persistence required)
- **Cache**: Redis 7+ (if caching required)

## Governance

### Amendment Process

1. Proposed amendments MUST be documented with rationale and impact analysis
2. Amendments MUST be reviewed and approved by project maintainers
3. Version MUST be incremented following semantic versioning:
   - **MAJOR**: Backward incompatible governance/principle changes
   - **MINOR**: New principles or materially expanded guidance
   - **PATCH**: Clarifications, wording fixes, non-semantic refinements
4. All dependent templates MUST be updated to reflect amendments
5. Migration plan MUST be provided for breaking changes

### Compliance Review

- All pull requests MUST verify compliance with constitution principles
- Complexity MUST be justified in plan.md Complexity Tracking section
- Violations MUST be documented with rationale for why simpler alternatives were rejected
- Constitution supersedes all other practices and guidelines

### Enforcement

- CI/CD pipeline MUST enforce quality gates automatically
- Code reviews MUST verify architectural compliance
- Security scans MUST run on every commit
- Performance tests MUST run before production deployment
- Non-compliance MUST block merges until resolved

**Version**: 3.0.0 | **Ratified**: 2026-01-14 | **Last Amended**: 2026-01-14
