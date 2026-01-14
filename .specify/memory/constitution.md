<!--
Sync Impact Report:
- Version change: 2.0.0 → 2.1.0
- Modified principles: All principles rewritten from template placeholders to concrete educational content standards
- Added sections: Educational Standards, Content Quality Gates
- Removed sections: None
- Templates requiring updates:
  ✅ plan-template.md - Constitution Check section aligns with new principles
  ✅ spec-template.md - User story structure aligns with chapter requirements
  ✅ tasks-template.md - Task categorization reflects content validation principles
- Follow-up TODOs: None
- Rationale: MINOR version bump - New principles added and materially expanded guidance for educational content
-->

# Physical AI & Humanoid Robotics Textbook Constitution

## Core Principles

### I. Structure-First Validation (NON-NEGOTIABLE)

**Rule**: All chapter content MUST validate structure before generating content. No content generation without validated structure.

**Requirements**:
- Every chapter MUST contain exactly 7 required sections: index.md, learning-objectives.md, concepts.md, hands-on-lab.md, exercises.md, quiz.md, faqs.md
- Structure validation MUST pass before any content is written
- Missing sections MUST be flagged and created before content generation proceeds
- Deterministic output: Same specification produces same structure every time

**Rationale**: Structure validation prevents incomplete chapters and ensures consistent learning experience. Students expect predictable navigation and complete content in every chapter.

### II. Code Quality Guarantee (NON-NEGOTIABLE)

**Rule**: All code examples MUST be complete, runnable, and tested. No placeholder code, no "TODO" comments, no untested snippets.

**Requirements**:
- Every code example MUST be executable without modification
- Code MUST target Python 3.11+ on Ubuntu 22.04 LTS (ROS 2 Humble/Iron compatibility)
- Code MUST include necessary imports, dependencies, and setup instructions
- Code MUST be tested before inclusion in published content
- Code MUST follow ROS 2 best practices and conventions
- Error handling MUST be included where appropriate (not just happy path)

**Rationale**: Students copy-paste code examples. Broken or incomplete code destroys trust and wastes learning time. Every example must work exactly as shown.

### III. Module Completeness

**Rule**: No placeholders in published content. Every section MUST be complete and production-ready.

**Requirements**:
- Learning objectives MUST be measurable (3-5 per chapter)
- Concepts MUST include Mermaid diagrams for visual learners
- Hands-on labs MUST provide step-by-step instructions with expected outputs
- Exercises MUST span three difficulty levels (beginner/intermediate/advanced)
- Quizzes MUST include 5-10 questions with explanations
- FAQs MUST be RAG-ready (clear Q&A format for retrieval systems)
- No "Coming soon", "TODO", or "[Placeholder]" text in published chapters

**Rationale**: Incomplete content signals low quality and frustrates learners. Each chapter must stand alone as a complete learning module.

### IV. Educational Standards

**Rule**: Content MUST follow pedagogical best practices for technical education.

**Requirements**:
- Learning objectives MUST use Bloom's taxonomy verbs (understand, apply, analyze, create)
- Concepts MUST progress from simple to complex (scaffolding)
- Examples MUST be relevant to robotics applications (no generic "foo/bar" examples)
- Assessments MUST align with learning objectives
- Hands-on labs MUST reinforce concepts through practice
- Exercises MUST provide immediate feedback or solutions
- Content MUST be accessible to beginners while challenging intermediate learners

**Rationale**: Educational content requires pedagogical rigor. Random technical documentation does not equal effective teaching.

### V. Bilingual Readiness

**Rule**: All English content MUST be translation-ready for Urdu localization.

**Requirements**:
- Use clear, concise English (avoid idioms, slang, cultural references)
- Keep sentences under 25 words where possible
- Use consistent terminology throughout (maintain glossary)
- Structure content with translation in mind (avoid embedded text in images)
- Test RTL (right-to-left) layout compatibility
- Preserve Markdown structure in translations

**Rationale**: Urdu translations expand accessibility to millions of learners. Content must be designed for translation from the start, not retrofitted.

### VI. Observability & Validation

**Rule**: Every chapter MUST pass automated validation before certification.

**Requirements**:
- Structure validation: All 7 sections present
- Link validation: No broken internal/external links
- Code validation: All examples execute successfully
- Diagram validation: All Mermaid diagrams render correctly
- Metadata validation: Frontmatter complete and correct
- Cross-reference validation: Chapter dependencies documented

**Rationale**: Manual review misses errors. Automated validation ensures consistent quality across all chapters.

### VII. Simplicity & Focus

**Rule**: Each chapter covers ONE major topic. No scope creep, no tangential content.

**Requirements**:
- Chapter title MUST clearly indicate single topic (e.g., "ROS 2 Communication Patterns", not "ROS 2 Basics")
- Content MUST stay within chapter scope (cross-cutting concerns go in dedicated chapters)
- Dependencies on other chapters MUST be explicit
- Avoid: combining multiple topics, "everything you need to know" chapters, kitchen-sink modules

**Rationale**: Focused chapters are easier to learn, maintain, and translate. Students can master one topic before moving to the next.

## Educational Standards

### Chapter Structure Requirements

Every chapter MUST follow this structure:

1. **index.md**: Chapter overview, prerequisites, learning path
2. **learning-objectives.md**: 3-5 measurable objectives using Bloom's taxonomy
3. **concepts.md**: Core concepts with Mermaid diagrams (600+ lines for complex topics)
4. **hands-on-lab.md**: Step-by-step practical exercise with expected outputs
5. **exercises.md**: Practice problems at three difficulty levels
6. **quiz.md**: 5-10 assessment questions with explanations
7. **faqs.md**: Common questions in Q&A format (RAG-ready)

### Content Quality Gates

Before marking a chapter as "certified":

- [ ] All 7 sections present and complete (no placeholders)
- [ ] All code examples tested and executable
- [ ] All Mermaid diagrams render correctly
- [ ] All internal links resolve correctly
- [ ] Learning objectives align with assessments
- [ ] Hands-on lab tested end-to-end
- [ ] Exercises have solutions or clear success criteria
- [ ] Quiz questions have explanations
- [ ] FAQs cover common student questions
- [ ] Content reviewed for bilingual readiness

### Code Example Standards

All code examples MUST include:

```python
# Clear description of what this code does
# Prerequisites: ROS 2 Humble, Python 3.11+
# Expected output: [describe what student should see]

import rclpy  # All imports explicit
from rclpy.node import Node

class ExampleNode(Node):
    """Clear docstring explaining purpose."""

    def __init__(self):
        super().__init__('example_node')
        self.get_logger().info('Node started')  # Observable behavior

    def example_method(self):
        """Method with clear purpose and error handling."""
        try:
            # Implementation with comments for learning
            pass
        except Exception as e:
            self.get_logger().error(f'Error: {e}')

def main(args=None):
    rclpy.init(args=args)
    node = ExampleNode()
    rclpy.spin(node)
    node.destroy_node()
    rclpy.shutdown()

if __name__ == '__main__':
    main()
```

## Development Workflow

### Spec-Driven Development (SpecKitPlus)

All content development follows this workflow:

1. **Specification** (`/sp.specify`): Define chapter requirements and scope
2. **Planning** (`/sp.plan`): Design chapter structure and content outline
3. **Task Generation** (`/sp.tasks`): Break down into actionable tasks
4. **Implementation** (`/sp.implement`): Generate content following validated structure
5. **Validation**: Run automated checks (structure, code, links, diagrams)
6. **Certification**: Mark chapter as complete only after all gates pass

### Quality Enforcement

- **Pre-commit**: Structure validation, code linting, link checking
- **Pre-merge**: Full chapter validation, cross-reference checking
- **Pre-publish**: End-to-end testing, bilingual readiness check

### Complexity Justification

If violating simplicity principles (e.g., combining topics, exceeding scope):

| Violation | Why Needed | Simpler Alternative Rejected Because |
|-----------|------------|-------------------------------------|
| [Specific violation] | [Concrete justification] | [Why simpler approach insufficient] |

## Governance

### Amendment Process

1. Propose amendment with rationale and impact analysis
2. Update constitution with version bump (MAJOR/MINOR/PATCH)
3. Propagate changes to dependent templates (plan, spec, tasks)
4. Document in Sync Impact Report
5. Create ADR for significant governance changes

### Versioning Policy

- **MAJOR**: Backward-incompatible changes (e.g., removing required sections)
- **MINOR**: New principles or materially expanded guidance (e.g., new quality gates)
- **PATCH**: Clarifications, wording improvements, typo fixes

### Compliance Review

- All PRs MUST verify compliance with constitution principles
- Chapter certification MUST validate against all quality gates
- Complexity violations MUST be justified in writing
- Use CLAUDE.md for runtime development guidance

**Version**: 2.1.0 | **Ratified**: 2026-01-13 | **Last Amended**: 2026-01-14
