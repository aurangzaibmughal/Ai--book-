---
description: "Task list for chapter restructuring implementation"
---

# Tasks: Chapter Restructuring (Path A)

**Input**: Design documents from `/specs/001-chapter-restructuring/`
**Prerequisites**: plan.md (required), spec.md (required for user stories), research.md, data-model.md, quickstart.md

**Tests**: No explicit test tasks - validation through build checks and manual verification per quickstart.md

**Organization**: Tasks are grouped by user story to enable independent implementation and testing of each story.

## Format: `[ID] [P?] [Story] Description`

- **[P]**: Can run in parallel (different files, no dependencies)
- **[Story]**: Which user story this task belongs to (e.g., US1, US2, US3)
- Include exact file paths in descriptions

## Path Conventions

- Documentation project: `docs/chapters/` for content, `sidebars.js` for navigation
- Configuration: `docusaurus.config.js`, `README.md`
- Translations: `i18n/ur/docusaurus-plugin-content-docs/current/chapters/`

---

## Phase 1: Setup (Shared Infrastructure)

**Purpose**: Project initialization and backup before restructuring

- [X] T001 Create backup branch for rollback safety: `git branch backup-before-restructuring`
- [X] T002 [P] Verify Node.js 18.0+ installed: `node --version`
- [X] T003 [P] Verify npm dependencies installed: `npm install`
- [X] T004 [P] Verify git is available: `git --version`
- [X] T005 [P] Verify ripgrep installed for link discovery: `rg --version` (or install if missing)
- [X] T006 Run baseline build to ensure starting point is valid: `npm run build`
- [X] T007 Document current chapter structure: `ls -la docs/chapters/ > pre-restructure-snapshot.txt`

---

## Phase 2: Foundational (Blocking Prerequisites)

**Purpose**: Core infrastructure that MUST be complete before ANY user story can be implemented

**⚠️ CRITICAL**: No user story work can begin until this phase is complete

- [X] T008 Create structure validation script in `scripts/validate-chapter-structure.sh` to check all chapters have 7 required files
- [X] T009 [P] Create link discovery script in `scripts/find-chapter-links.sh` using ripgrep to find all chapter references
- [X] T010 [P] Create cross-reference update helper in `scripts/update-chapter-refs.sh` for batch link updates
- [X] T011 Run structure validation on existing chapters: `bash scripts/validate-chapter-structure.sh`
- [X] T012 Run link discovery to catalog all current chapter references: `bash scripts/find-chapter-links.sh > chapter-links-baseline.txt`
- [X] T013 Verify Chapter 2 certification status (must remain 100% certified): Check `docs/chapters/chapter-02-ros2-architecture/` for completeness

**Checkpoint**: Foundation ready - user story implementation can now begin in parallel

---

## Phase 3: User Story 1 - Rename Chapter 3 to Match Content (Priority: P1) 🎯 MVP

**Goal**: Fix content-title mismatch by renaming Chapter 3 to "ROS 2 Communication Patterns"

**Independent Test**: Navigate to Chapter 3, verify title is "ROS 2 Communication Patterns" and content covers topics/publishers/subscribers/services/actions

### Implementation for User Story 1

- [X] T014 [US1] Rename Chapter 3 directory using git mv: `git mv docs/chapters/chapter-03-ros2-workspace docs/chapters/chapter-03-ros2-communication-patterns`
- [X] T015 [P] [US1] Update title in index.md: `docs/chapters/chapter-03-ros2-communication-patterns/index.md` (change to "ROS 2 Communication Patterns")
- [X] T016 [P] [US1] Update title in learning-objectives.md: `docs/chapters/chapter-03-ros2-communication-patterns/learning-objectives.md`
- [X] T017 [P] [US1] Update title in concepts.md: `docs/chapters/chapter-03-ros2-communication-patterns/concepts.md`
- [X] T018 [P] [US1] Update title in hands-on-lab.md: `docs/chapters/chapter-03-ros2-communication-patterns/hands-on-lab.md`
- [X] T019 [P] [US1] Update title in exercises.md: `docs/chapters/chapter-03-ros2-communication-patterns/exercises.md`
- [X] T020 [P] [US1] Update title in quiz.md: `docs/chapters/chapter-03-ros2-communication-patterns/quiz.md`
- [X] T021 [P] [US1] Update title in faqs.md: `docs/chapters/chapter-03-ros2-communication-patterns/faqs.md`
- [X] T022 [US1] Find all incoming cross-references to Chapter 3: `rg 'chapter-03-ros2-workspace' docs/chapters/ --type md -l`
- [X] T023 [US1] Update cross-references in all files found (replace `chapter-03-ros2-workspace` with `chapter-03-ros2-communication-patterns`)
- [X] T024 [US1] Update Chapter 3 navigation entry in `sidebars.js` (change label to "Chapter 3: ROS 2 Communication Patterns" and path to `chapters/chapter-03-ros2-communication-patterns/index`)
- [X] T025 [US1] Run build validation to check for broken links: `npm run build`
- [X] T026 [US1] Verify git history preserved: `git log --follow --oneline docs/chapters/chapter-03-ros2-communication-patterns/concepts.md`
- [X] T027 [US1] Commit User Story 1 changes: `git add . && git commit -m "feat(US1): rename Chapter 3 to Communication Patterns"`

**Checkpoint**: At this point, User Story 1 should be fully functional and testable independently

---

## Phase 4: User Story 2 - Create Workspace Chapter Content (Priority: P2)

**Goal**: Fill critical content gap by creating new Chapter 4 "ROS 2 Workspace & Build System"

**Independent Test**: Navigate to Chapter 4, verify all 7 sections present with complete content (600+ lines concepts, working code examples, Mermaid diagrams)

### Implementation for User Story 2

- [X] T028 [US2] Create Chapter 4 directory: `mkdir -p docs/chapters/chapter-04-ros2-workspace-build-system`
- [X] T029 [P] [US2] Create index.md with chapter overview in `docs/chapters/chapter-04-ros2-workspace-build-system/index.md`
- [X] T030 [P] [US2] Create learning-objectives.md with 3-5 measurable objectives using Bloom's taxonomy in `docs/chapters/chapter-04-ros2-workspace-build-system/learning-objectives.md`
- [X] T031 [US2] Create concepts.md with 600+ lines covering workspace anatomy, colcon, packages in `docs/chapters/chapter-04-ros2-workspace-build-system/concepts.md`
- [X] T032 [US2] Add Mermaid diagram of workspace structure to concepts.md (src/, build/, install/, log/ directories)
- [X] T033 [US2] Create code-examples.md with workspace creation commands, package.xml templates, CMakeLists.txt examples in `docs/chapters/chapter-04-ros2-workspace-build-system/code-examples.md`
- [X] T034 [US2] Create hands-on-lab.md with step-by-step workspace creation (5+ steps with expected outputs) in `docs/chapters/chapter-04-ros2-workspace-build-system/hands-on-lab.md`
- [X] T035 [P] [US2] Create exercises.md with beginner/intermediate/advanced problems in `docs/chapters/chapter-04-ros2-workspace-build-system/exercises.md`
- [X] T036 [P] [US2] Create quiz.md with 5-10 questions and explanations in `docs/chapters/chapter-04-ros2-workspace-build-system/quiz.md`
- [X] T037 [P] [US2] Create faqs.md in Q&A format (RAG-ready) in `docs/chapters/chapter-04-ros2-workspace-build-system/faqs.md`
- [X] T038 [US2] Test all code examples in hands-on-lab.md and code-examples.md (verify commands execute successfully)
- [X] T039 [US2] Validate no placeholder text exists: `grep -i "TODO\|placeholder\|coming soon" docs/chapters/chapter-04-ros2-workspace-build-system/*.md`
- [X] T040 [US2] Verify concepts.md has 600+ lines: `wc -l docs/chapters/chapter-04-ros2-workspace-build-system/concepts.md`
- [X] T041 [US2] Add Chapter 4 navigation entry to `sidebars.js` at position 4 (label: "Chapter 4: ROS 2 Workspace & Build System", path: `chapters/chapter-04-ros2-workspace-build-system/index`)
- [X] T042 [US2] Run structure validation on Chapter 4: `bash scripts/validate-chapter-structure.sh docs/chapters/chapter-04-ros2-workspace-build-system/`
- [X] T043 [US2] Run build validation: `npm run build`
- [X] T044 [US2] Commit User Story 2 changes: `git add . && git commit -m "feat(US2): create Chapter 4 Workspace & Build System"`

**Checkpoint**: At this point, User Stories 1 AND 2 should both work independently

---

## Phase 5: User Story 3 - Renumber Subsequent Chapters (Priority: P3)

**Goal**: Maintain sequential numbering by renumbering chapters 4-13 to 5-14

**Independent Test**: Navigate through chapters 5-14, verify sequential numbering, all cross-references resolve, sidebar shows correct order

### Implementation for User Story 3

**Note**: Renumber in REVERSE order (13→14, 12→13, ..., 4→5) to avoid naming conflicts

- [X] T045 [US3] Rename chapter-13 to chapter-14: `git mv docs/chapters/chapter-13-capstone-project docs/chapters/chapter-14-capstone-project`
- [X] T046 [US3] Rename chapter-12 to chapter-13: `git mv docs/chapters/chapter-12-deployment docs/chapters/chapter-13-deployment`
- [X] T047 [US3] Rename chapter-11 to chapter-12: `git mv docs/chapters/chapter-11-ai-integration docs/chapters/chapter-12-ai-integration`
- [X] T048 [US3] Rename chapter-10 to chapter-11: `git mv docs/chapters/chapter-10-humanoid-locomotion docs/chapters/chapter-11-humanoid-locomotion`
- [X] T049 [US3] Rename chapter-09 to chapter-10: `git mv docs/chapters/chapter-09-manipulation docs/chapters/chapter-10-manipulation`
- [X] T050 [US3] Rename chapter-08 to chapter-09: `git mv docs/chapters/chapter-08-perception docs/chapters/chapter-09-perception`
- [X] T051 [US3] Rename chapter-07 to chapter-08: `git mv docs/chapters/chapter-07-navigation docs/chapters/chapter-08-navigation`
- [X] T052 [US3] Rename chapter-06 to chapter-07: `git mv docs/chapters/chapter-06-ros2-control docs/chapters/chapter-07-ros2-control`
- [X] T053 [US3] Rename chapter-05 to chapter-06: `git mv docs/chapters/chapter-05-gazebo-simulation docs/chapters/chapter-06-gazebo-simulation`
- [X] T054 [US3] Rename chapter-04 to chapter-05: `git mv docs/chapters/chapter-04-urdf-modeling docs/chapters/chapter-05-urdf-modeling`
- [X] T055 [US3] Find all cross-references to old chapter numbers: `rg 'chapter-(04|05|06|07|08|09|10|11|12|13)-' docs/chapters/ --type md -l`
- [X] T056 [US3] Update cross-references for chapter-04→05: Replace `chapter-04-urdf-modeling` with `chapter-05-urdf-modeling` in all files
- [X] T057 [US3] Update cross-references for chapter-05→06: Replace `chapter-05-gazebo-simulation` with `chapter-06-gazebo-simulation` in all files
- [X] T058 [US3] Update cross-references for chapter-06→07: Replace `chapter-06-ros2-control` with `chapter-07-ros2-control` in all files
- [X] T059 [US3] Update cross-references for chapter-07→08: Replace `chapter-07-navigation` with `chapter-08-navigation` in all files
- [X] T060 [US3] Update cross-references for chapter-08→09: Replace `chapter-08-perception` with `chapter-09-perception` in all files
- [X] T061 [US3] Update cross-references for chapter-09→10: Replace `chapter-09-manipulation` with `chapter-10-manipulation` in all files
- [X] T062 [US3] Update cross-references for chapter-10→11: Replace `chapter-10-humanoid-locomotion` with `chapter-11-humanoid-locomotion` in all files
- [X] T063 [US3] Update cross-references for chapter-11→12: Replace `chapter-11-ai-integration` with `chapter-12-ai-integration` in all files
- [X] T064 [US3] Update cross-references for chapter-12→13: Replace `chapter-12-deployment` with `chapter-13-deployment` in all files
- [X] T065 [US3] Update cross-references for chapter-13→14: Replace `chapter-13-capstone-project` with `chapter-14-capstone-project` in all files
- [X] T066 [US3] Update sidebar navigation in `sidebars.js` for all renumbered chapters (update labels and paths for chapters 5-14)
- [X] T067 [US3] Check docusaurus.config.js for chapter-specific references: `grep 'chapter-' docusaurus.config.js`
- [X] T068 [US3] Update any chapter references found in docusaurus.config.js (if any)
- [X] T069 [US3] Verify sequential numbering: `ls -d docs/chapters/chapter-*/ | sed 's/.*chapter-\([0-9]*\)-.*/\1/' | sort -n`
- [X] T070 [US3] Run build validation: `npm run build`
- [X] T071 [US3] Verify git history preserved for renumbered chapters: `git log --follow --oneline docs/chapters/chapter-05-urdf-modeling/index.md`
- [X] T072 [US3] Commit User Story 3 changes: `git add . && git commit -m "feat(US3): renumber chapters 4-13 to 5-14"`

**Checkpoint**: All user stories should now be independently functional

---

## Phase 6: Polish & Cross-Cutting Concerns

**Purpose**: Final validation and documentation updates

- [X] T073 [P] Check README.md for chapter-specific examples: `grep 'chapter-' README.md`
- [X] T074 Update README.md if it contains old chapter references (update to new chapter numbers)
- [X] T075 [P] Update Urdu translation directory structure in `i18n/ur/docusaurus-plugin-content-docs/current/chapters/` to match new English structure (rename directories)
- [X] T076 [P] Mark Urdu translations as out-of-sync for manual translation updates: Create `i18n/ur/TRANSLATION-TODO.md` documenting needed updates
- [X] T077 Run complete validation per quickstart.md Step 1: Verify Chapter 3 renamed correctly
- [X] T078 Run complete validation per quickstart.md Step 2: Verify Chapter 4 created with all 7 sections
- [X] T079 Run complete validation per quickstart.md Step 3: Verify chapters 5-14 renumbered correctly
- [X] T080 Run complete validation per quickstart.md Step 4: Verify all internal links resolve (zero 404s)
- [X] T081 Run complete validation per quickstart.md Step 5: Verify build succeeds (`npm run build`)
- [X] T082 Run complete validation per quickstart.md Step 6: Verify sidebar navigation correct
- [X] T083 Run complete validation per quickstart.md Step 7: Verify git history preserved
- [X] T084 Run dev server and manually test navigation: `npm start` (click through chapters, verify no 404s)
- [X] T085 Clean up temporary files: Remove `pre-restructure-snapshot.txt`, `chapter-links-baseline.txt`, helper scripts if no longer needed
- [X] T086 Create final commit with all changes: `git add . && git commit -m "feat: complete chapter restructuring (Path A) - rename Ch3, create Ch4, renumber 4-13→5-14"`
- [X] T087 Verify Chapter 2 certification still intact (100% certified): Check `docs/chapters/chapter-02-ros2-architecture/` unchanged

---

## Dependencies & Execution Order

### Phase Dependencies

- **Setup (Phase 1)**: No dependencies - can start immediately
- **Foundational (Phase 2)**: Depends on Setup completion - BLOCKS all user stories
- **User Stories (Phase 3-5)**: All depend on Foundational phase completion
  - User Story 1 (P1): Can start after Foundational - No dependencies on other stories
  - User Story 2 (P2): Can start after Foundational - No dependencies on other stories (independent)
  - User Story 3 (P3): SHOULD start after US1 and US2 complete (to avoid conflicts with directory renames)
- **Polish (Phase 6)**: Depends on all user stories being complete

### User Story Dependencies

- **User Story 1 (P1)**: Can start after Foundational (Phase 2) - No dependencies on other stories
- **User Story 2 (P2)**: Can start after Foundational (Phase 2) - Independent of US1
- **User Story 3 (P3)**: RECOMMENDED to start after US1 and US2 complete (avoids merge conflicts with directory operations)

### Within Each User Story

- **User Story 1**: Directory rename → Title updates (parallel) → Cross-reference discovery → Cross-reference updates → Sidebar update → Validation
- **User Story 2**: Directory creation → File creation (parallel for most) → Content validation → Sidebar update → Validation
- **User Story 3**: Directory renames (sequential, reverse order) → Cross-reference updates (can be parallel per chapter) → Sidebar update → Validation

### Parallel Opportunities

- **Setup tasks**: T002, T003, T004, T005 can run in parallel (different tools)
- **Foundational tasks**: T009, T010 can run in parallel (different scripts)
- **User Story 1 title updates**: T015-T021 can run in parallel (different files)
- **User Story 2 file creation**: T029, T030, T035, T036, T037 can run in parallel (different files)
- **User Story 3 cross-reference updates**: T056-T065 can run in parallel (different chapter references)
- **Polish validation**: T073, T075, T076 can run in parallel (different areas)

---

## Parallel Example: User Story 1

```bash
# Launch all title update tasks together:
Task T015: Update title in index.md
Task T016: Update title in learning-objectives.md
Task T017: Update title in concepts.md
Task T018: Update title in hands-on-lab.md
Task T019: Update title in exercises.md
Task T020: Update title in quiz.md
Task T021: Update title in faqs.md
```

---

## Implementation Strategy

### MVP First (User Story 1 Only)

1. Complete Phase 1: Setup
2. Complete Phase 2: Foundational (CRITICAL - blocks all stories)
3. Complete Phase 3: User Story 1 (Rename Chapter 3)
4. **STOP and VALIDATE**: Test User Story 1 independently per quickstart.md
5. Deploy/demo if ready

### Incremental Delivery

1. Complete Setup + Foundational → Foundation ready
2. Add User Story 1 → Test independently → Commit (MVP!)
3. Add User Story 2 → Test independently → Commit
4. Add User Story 3 → Test independently → Commit
5. Complete Polish → Final validation → Deploy

### Sequential Strategy (Recommended)

Due to directory operations, execute user stories sequentially:

1. Complete Setup + Foundational
2. Execute User Story 1 (P1) → Commit
3. Execute User Story 2 (P2) → Commit
4. Execute User Story 3 (P3) → Commit (after US1 and US2 to avoid conflicts)
5. Execute Polish → Final commit

---

## Notes

- [P] tasks = different files, no dependencies
- [Story] label maps task to specific user story for traceability
- Each user story should be independently completable and testable
- Use `git mv` exclusively for all directory/file renames to preserve history
- Validate after each user story completion (run `npm run build`)
- Commit after each user story or logical group
- Stop at any checkpoint to validate story independently
- Avoid: manual copy/delete (loses history), skipping validation, batching all changes into one commit
