# Feature Specification: Chapter Restructuring (Path A)

**Feature Branch**: `001-chapter-restructuring`
**Created**: 2026-01-14
**Status**: Draft
**Input**: User description: "Implement Path A: rename Chapter 3 to Communication Patterns, create new Chapter 4 for Workspace & Build System, renumber chapters 4-13 to 5-14"

## User Scenarios & Testing *(mandatory)*

### User Story 1 - Rename Chapter 3 to Match Content (Priority: P1)

As a student learning ROS 2, I need Chapter 3's title to accurately reflect its content (Communication Patterns) so that I can quickly find the information I'm looking for without confusion.

**Why this priority**: This is the most critical issue causing immediate confusion. Students expect "ROS 2 Workspace" content but find communication patterns instead. This breaks trust and wastes learning time.

**Independent Test**: Navigate to Chapter 3 in the textbook. The chapter title should be "ROS 2 Communication Patterns" and match the actual content (topics, publishers, subscribers, services, actions). All 7 required sections should be present and complete.

**Acceptance Scenarios**:

1. **Given** a student navigates to Chapter 3, **When** they view the chapter title and table of contents, **Then** they see "ROS 2 Communication Patterns" as the title and communication-related topics in the content
2. **Given** a student searches for "communication patterns" in the textbook, **When** they view search results, **Then** Chapter 3 appears as the primary result
3. **Given** the chapter directory exists at `docs/chapters/chapter-03-ros2-workspace/`, **When** the restructuring is complete, **Then** the directory is renamed to `docs/chapters/chapter-03-ros2-communication-patterns/`

---

### User Story 2 - Create Workspace Chapter Content (Priority: P2)

As a student learning ROS 2, I need a dedicated chapter covering workspace setup and build systems so that I can learn how to organize and build ROS 2 projects effectively.

**Why this priority**: This fills a critical content gap. Workspace and build system knowledge is essential for practical ROS 2 development. Without this chapter, students lack foundational skills for project organization.

**Independent Test**: Navigate to Chapter 4 in the textbook. The chapter should be titled "ROS 2 Workspace & Build System" and contain all 7 required sections (index, learning-objectives, concepts, hands-on-lab, exercises, quiz, faqs) with complete, production-ready content about workspaces, packages, and build tools.

**Acceptance Scenarios**:

1. **Given** a student completes Chapter 3 (Communication Patterns), **When** they navigate to Chapter 4, **Then** they find complete content about ROS 2 workspaces, colcon build system, and package management
2. **Given** a student needs to create a ROS 2 workspace, **When** they follow the Chapter 4 hands-on lab, **Then** they successfully create a workspace with proper structure and build their first package
3. **Given** the textbook structure, **When** Chapter 4 is created, **Then** it contains 600+ lines of concepts, working code examples, and Mermaid diagrams showing workspace structure

---

### User Story 3 - Renumber Subsequent Chapters (Priority: P3)

As a content maintainer, I need all chapters numbered sequentially (4→5, 5→6, etc.) so that the textbook maintains a logical, consistent structure without gaps or confusion.

**Why this priority**: This ensures long-term maintainability and consistency. While less urgent than fixing content mismatches, sequential numbering is essential for professional educational materials.

**Independent Test**: Navigate through chapters 5-14 in the textbook. Each chapter number should be sequential with no gaps. All internal cross-references (links between chapters) should resolve correctly. The sidebar navigation should show chapters in correct order.

**Acceptance Scenarios**:

1. **Given** the original Chapter 4 (URDF Modeling), **When** restructuring is complete, **Then** it becomes Chapter 5 with updated directory name and all internal references
2. **Given** any chapter that references another chapter, **When** restructuring is complete, **Then** all cross-reference links point to the correct new chapter numbers
3. **Given** the sidebar navigation in `sidebars.js`, **When** restructuring is complete, **Then** all chapter entries reflect the new numbering (5-14 instead of 4-13)
4. **Given** a student clicks any internal link, **When** the link is followed, **Then** it navigates to the correct chapter without 404 errors

---

### Edge Cases

- What happens when a chapter has external references (e.g., bookmarks, citations in other documents)?
- How does the system handle translation files in `i18n/ur/` that reference old chapter numbers?
- What happens if a chapter directory rename fails partway through (e.g., file system permissions)?
- How are GitHub issues or pull requests that reference old chapter numbers handled?
- What happens to git history and blame information when directories are renamed?

## Requirements *(mandatory)*

### Functional Requirements

- **FR-001**: System MUST rename Chapter 3 directory from `chapter-03-ros2-workspace` to `chapter-03-ros2-communication-patterns`
- **FR-002**: System MUST update Chapter 3 title in all 7 section files (index.md, learning-objectives.md, concepts.md, hands-on-lab.md, exercises.md, quiz.md, faqs.md)
- **FR-003**: System MUST create new Chapter 4 directory `chapter-04-ros2-workspace-build-system` with all 7 required sections
- **FR-004**: System MUST generate complete, production-ready content for Chapter 4 following constitution principles (no placeholders, tested code examples, Mermaid diagrams)
- **FR-005**: System MUST renumber chapters 4-13 to 5-14 by renaming directories (e.g., `chapter-04-urdf-modeling` → `chapter-05-urdf-modeling`)
- **FR-006**: System MUST update all internal cross-references in chapter content to reflect new chapter numbers
- **FR-007**: System MUST update `sidebars.js` navigation structure with new chapter numbers and paths
- **FR-008**: System MUST update `docusaurus.config.js` if it contains chapter-specific references
- **FR-009**: System MUST validate all internal links resolve correctly after restructuring
- **FR-010**: System MUST preserve git history for renamed directories using `git mv` command
- **FR-011**: System MUST update Urdu translation files in `i18n/ur/` to match new chapter structure
- **FR-012**: System MUST run structure validation to ensure all chapters have 7 required sections
- **FR-013**: System MUST update README.md if it contains chapter-specific examples or references

### Key Entities

- **Chapter**: Represents a learning module with number (1-14), title, directory path (`docs/chapters/chapter-##-name/`), and 7 required content files
- **Cross-Reference**: Internal link from one chapter to another, containing source chapter, target chapter, link text, and file path
- **Navigation Entry**: Item in `sidebars.js` with label, chapter number, and file path reference
- **Content File**: Individual markdown file within a chapter (index.md, learning-objectives.md, etc.) with frontmatter and content
- **Translation File**: Urdu version of content in `i18n/ur/docusaurus-plugin-content-docs/current/chapters/` mirroring English structure

## Success Criteria *(mandatory)*

### Measurable Outcomes

- **SC-001**: Students can locate workspace content by navigating to Chapter 4 and find complete content (all 7 sections present)
- **SC-002**: Chapter 3 title matches its content with 100% accuracy (title says "Communication Patterns", content covers communication patterns)
- **SC-003**: All internal links resolve successfully with zero 404 errors when clicking between chapters
- **SC-004**: Chapter numbering is sequential from 1-14 with no gaps or duplicates
- **SC-005**: Sidebar navigation displays chapters in correct order (1, 2, 3, 4, 5...14) with accurate titles
- **SC-006**: Students can complete the Chapter 4 hands-on lab and successfully create a ROS 2 workspace following the instructions
- **SC-007**: Build process completes successfully with no broken links or missing files (`npm run build` exits with code 0)
- **SC-008**: Search functionality returns Chapter 3 for "communication patterns" queries and Chapter 4 for "workspace" queries
- **SC-009**: Git history is preserved for all renamed chapters (can trace file history through renames)
- **SC-010**: Restructuring completes without breaking existing certified chapters (Chapter 2 remains 100% certified)

## Assumptions

- The current Chapter 3 content (600+ lines concepts, 900+ lines code examples) is high quality and should be preserved
- Chapter 4 workspace content will follow the same quality standards as existing chapters (tested code, Mermaid diagrams, complete sections)
- Docusaurus handles directory renames gracefully when using `git mv`
- Students may have bookmarked old chapter URLs, but this is acceptable for a one-time restructuring
- The main branch is the source of truth; no active feature branches depend on old chapter numbers
- Translation updates can be done after English restructuring is complete
- Chapter dependencies are documented in each chapter's prerequisites section

## Dependencies

- Completion depends on Chapter 2 remaining stable (already 100% certified)
- New Chapter 4 content generation depends on workspace/build system research
- Cross-reference updates depend on identifying all internal links across chapters
- Sidebar updates depend on understanding Docusaurus configuration structure

## Out of Scope

- Updating external references (blog posts, social media, external documentation)
- Notifying students who bookmarked old chapter URLs
- Creating redirects from old chapter URLs to new ones (Docusaurus limitation)
- Updating chapter content beyond title/number changes (content quality improvements are separate)
- Translating new Chapter 4 content to Urdu (will be done in separate translation phase)
