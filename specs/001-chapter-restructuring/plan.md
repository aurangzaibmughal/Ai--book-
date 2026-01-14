# Implementation Plan: Chapter Restructuring (Path A)

**Branch**: `001-chapter-restructuring` | **Date**: 2026-01-14 | **Spec**: [spec.md](./spec.md)
**Input**: Feature specification from `/specs/001-chapter-restructuring/spec.md`

## Summary

Restructure the Physical AI & Humanoid Robotics textbook to fix content-title mismatches and fill critical content gaps. Rename Chapter 3 from "ROS 2 Workspace" to "ROS 2 Communication Patterns" (matching actual content), create new Chapter 4 for "ROS 2 Workspace & Build System" (filling missing content), and renumber chapters 4-13 to 5-14 for sequential consistency. This ensures students find expected content, fills essential workspace knowledge gap, and maintains professional educational structure.

## Technical Context

**Language/Version**: Markdown, Node.js 18.0+, Docusaurus 3.1.0
**Primary Dependencies**: Docusaurus, React 18.2, @docusaurus/preset-classic, git
**Storage**: File system (markdown files in `docs/chapters/`, configuration in `sidebars.js`, `docusaurus.config.js`)
**Testing**: Docusaurus build validation (`npm run build`), link checking, structure validation (7 sections per chapter)
**Target Platform**: Static site generator (Docusaurus), deployed to GitHub Pages
**Project Type**: Documentation project (educational content)
**Performance Goals**: Build completes in <2 minutes, zero broken links, all chapters load in <2 seconds
**Constraints**: Must preserve git history using `git mv`, zero 404 errors, Chapter 2 certification must remain intact (100%)
**Scale/Scope**: 14 chapters total, 10 chapters to renumber (4→5 through 13→14), 1 new chapter to create (Chapter 4), ~70 content files affected

## Constitution Check

*GATE: Must pass before Phase 0 research. Re-check after Phase 1 design.*

### I. Structure-First Validation (NON-NEGOTIABLE)

**Status**: ⚠️ REQUIRES ATTENTION

- **Current State**: Chapter 3 has all 7 sections but wrong title. Chapters 4-13 exist with correct structure.
- **Required Action**: New Chapter 4 MUST have all 7 sections (index.md, learning-objectives.md, concepts.md, hands-on-lab.md, exercises.md, quiz.md, faqs.md) before content generation
- **Validation**: Run structure validation script after creating Chapter 4 directory structure
- **Gate**: PASS after Phase 1 (structure created before content)

### II. Code Quality Guarantee (NON-NEGOTIABLE)

**Status**: ⚠️ REQUIRES ATTENTION

- **Current State**: Existing chapters have tested code. New Chapter 4 needs code examples.
- **Required Action**: All code examples in new Chapter 4 MUST be tested (ROS 2 workspace creation, colcon build commands, package.xml examples)
- **Validation**: Test all bash commands and Python examples on Ubuntu 22.04 LTS with ROS 2 Humble
- **Gate**: PASS after Phase 1 (code examples tested before inclusion)

### III. Module Completeness

**Status**: ⚠️ REQUIRES ATTENTION

- **Current State**: Chapter 3 complete but misnamed. Chapter 4 doesn't exist yet.
- **Required Action**: New Chapter 4 MUST have complete content (no placeholders, 600+ lines concepts, working examples, Mermaid diagrams)
- **Validation**: Manual review of Chapter 4 content against completeness checklist
- **Gate**: PASS after Phase 1 (content generation complete)

### IV. Educational Standards

**Status**: ⚠️ REQUIRES ATTENTION

- **Current State**: Existing chapters follow Bloom's taxonomy and scaffolding.
- **Required Action**: New Chapter 4 MUST follow pedagogical standards (3-5 measurable objectives, simple-to-complex progression, robotics-relevant examples)
- **Validation**: Review learning objectives for Bloom's taxonomy verbs, check concept progression
- **Gate**: PASS after Phase 1 (content follows educational standards)

### V. Bilingual Readiness

**Status**: ⚠️ DEFERRED

- **Current State**: English content exists. Urdu translations in `i18n/ur/` need updates.
- **Required Action**: Update Urdu translation structure to match new chapter numbering
- **Validation**: Verify `i18n/ur/` directory structure mirrors English structure
- **Gate**: DEFERRED to post-implementation (translation updates separate phase per spec "Out of Scope")

### VI. Observability & Validation

**Status**: ✅ READY

- **Current State**: Build validation and link checking available via `npm run build`
- **Required Action**: Run validation after each restructuring step (rename, create, renumber)
- **Validation**: `npm run build` exits with code 0, zero broken links reported
- **Gate**: PASS (validation tools ready)

### VII. Simplicity & Focus

**Status**: ✅ ALIGNED

- **Current State**: Each chapter covers one topic, but Chapter 3 title doesn't match content
- **Required Action**: Ensure Chapter 3 title reflects communication patterns focus, Chapter 4 focuses solely on workspace/build system
- **Validation**: Review chapter titles and content for single-topic focus
- **Gate**: PASS (restructuring enforces this principle)

**Overall Gate Status**: ⚠️ CONDITIONAL PASS
- Proceed to Phase 0 research
- Re-validate after Phase 1 design (gates II, III, IV must pass before implementation)

## Project Structure

### Documentation (this feature)

```text
specs/001-chapter-restructuring/
├── plan.md              # This file (/sp.plan command output)
├── research.md          # Phase 0 output (/sp.plan command)
├── data-model.md        # Phase 1 output (/sp.plan command)
├── quickstart.md        # Phase 1 output (/sp.plan command)
└── tasks.md             # Phase 2 output (/sp.tasks command - NOT created by /sp.plan)
```

### Source Code (repository root)

```text
docs/chapters/
├── chapter-01-introduction/
├── chapter-02-ros2-architecture/
├── chapter-03-ros2-communication-patterns/  # RENAMED from chapter-03-ros2-workspace
│   ├── index.md
│   ├── learning-objectives.md
│   ├── concepts.md
│   ├── code-examples.md
│   ├── hands-on-lab.md
│   ├── exercises.md
│   ├── quiz.md
│   └── faqs.md
├── chapter-04-ros2-workspace-build-system/  # NEW CHAPTER
│   ├── index.md
│   ├── learning-objectives.md
│   ├── concepts.md
│   ├── code-examples.md
│   ├── hands-on-lab.md
│   ├── exercises.md
│   ├── quiz.md
│   └── faqs.md
├── chapter-05-urdf-modeling/                # RENUMBERED from chapter-04
├── chapter-06-gazebo-simulation/            # RENUMBERED from chapter-05
├── chapter-07-ros2-control/                 # RENUMBERED from chapter-06
├── chapter-08-navigation/                   # RENUMBERED from chapter-07
├── chapter-09-perception/                   # RENUMBERED from chapter-08
├── chapter-10-manipulation/                 # RENUMBERED from chapter-09
├── chapter-11-humanoid-locomotion/          # RENUMBERED from chapter-10
├── chapter-12-ai-integration/               # RENUMBERED from chapter-11
├── chapter-13-deployment/                   # RENUMBERED from chapter-12
└── chapter-14-capstone-project/             # RENUMBERED from chapter-13

sidebars.js                                  # UPDATED with new chapter numbers
docusaurus.config.js                         # CHECKED for chapter references
README.md                                    # UPDATED if contains chapter examples

i18n/ur/docusaurus-plugin-content-docs/current/chapters/  # UPDATED to match structure
```

**Structure Decision**: Documentation project with Docusaurus static site generator. All content in `docs/chapters/` with one directory per chapter. Each chapter contains 7-8 markdown files (7 required + optional code-examples.md). Navigation defined in `sidebars.js`. No source code compilation, only markdown content and React components.

## Complexity Tracking

> **No violations detected** - This restructuring aligns with all constitution principles and simplifies the structure by fixing content-title mismatches.

## Phase 0: Research

**Status**: Ready to execute

### Research Tasks

1. **Docusaurus Directory Renaming Best Practices**
   - Research: How Docusaurus handles directory renames in `docs/`
   - Research: Impact on build cache and hot reload
   - Research: URL structure changes and implications

2. **Git History Preservation**
   - Research: `git mv` command for preserving file history
   - Research: Batch renaming strategies for 10 chapters
   - Research: Verification methods for history preservation

3. **Cross-Reference Update Strategies**
   - Research: Tools for finding internal markdown links
   - Research: Regex patterns for chapter references
   - Research: Automated vs manual update approaches

4. **ROS 2 Workspace Content Structure**
   - Research: ROS 2 workspace concepts (src/, build/, install/, log/)
   - Research: colcon build system commands and options
   - Research: package.xml structure and dependencies
   - Research: Best practices for workspace organization

5. **Link Validation Tools**
   - Research: Docusaurus built-in link checking
   - Research: External tools (markdown-link-check, broken-link-checker)
   - Research: CI/CD integration for link validation

**Output**: research.md with decisions and rationale for each area

## Phase 1: Design

**Status**: Pending Phase 0 completion

### Design Artifacts

1. **data-model.md**: Entity definitions
   - Chapter entity (number, title, directory, files)
   - Cross-Reference entity (source, target, link text, file path)
   - Navigation Entry entity (label, path, order)
   - Content File entity (type, path, frontmatter, content)
   - Translation File entity (locale, path, sync status)

2. **quickstart.md**: Validation steps
   - Step 1: Verify Chapter 3 renamed correctly
   - Step 2: Verify Chapter 4 created with all 7 sections
   - Step 3: Verify chapters 5-14 renumbered correctly
   - Step 4: Verify all internal links resolve (zero 404s)
   - Step 5: Verify build succeeds (`npm run build`)
   - Step 6: Verify sidebar navigation correct
   - Step 7: Verify git history preserved

3. **contracts/**: Not applicable (no API endpoints for documentation project)

**Output**: data-model.md, quickstart.md

## Phase 2: Task Generation

**Status**: Pending Phase 1 completion

Tasks will be generated by `/sp.tasks` command based on this plan and the feature specification. Expected task phases:

- **Phase 1**: Setup (backup, validation tools)
- **Phase 2**: Foundational (structure validation, link discovery)
- **Phase 3**: User Story 1 - Rename Chapter 3 (P1)
- **Phase 4**: User Story 2 - Create Chapter 4 (P2)
- **Phase 5**: User Story 3 - Renumber Chapters (P3)
- **Phase 6**: Polish (final validation, documentation updates)

## Risk Analysis

### High Risk

1. **Broken Links**: Renumbering 10 chapters creates high risk of broken internal links
   - Mitigation: Automated link discovery and update, validation after each step
   - Rollback: Git revert if validation fails

2. **Git History Loss**: Incorrect use of file operations could lose chapter history
   - Mitigation: Use `git mv` exclusively, verify history preservation
   - Rollback: Git reflog recovery if needed

### Medium Risk

3. **Build Failures**: Directory renames might break Docusaurus build
   - Mitigation: Test build after each major change, incremental approach
   - Rollback: Git revert to last working state

4. **Translation Sync**: Urdu translations might get out of sync
   - Mitigation: Document translation updates needed, defer to separate phase
   - Rollback: Not critical (translations marked as out of scope)

### Low Risk

5. **External Bookmarks**: Students with bookmarked URLs will get 404s
   - Mitigation: Accept as one-time cost, document in release notes
   - Rollback: Not feasible (Docusaurus doesn't support redirects easily)

## Next Steps

1. Execute Phase 0: Generate research.md
2. Execute Phase 1: Generate data-model.md and quickstart.md
3. Run `/sp.tasks` to generate implementation tasks
4. Begin implementation with User Story 1 (P1 - Rename Chapter 3)
