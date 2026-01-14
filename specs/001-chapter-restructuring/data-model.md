# Data Model: Chapter Restructuring

**Feature**: Chapter Restructuring (Path A)
**Date**: 2026-01-14
**Purpose**: Define entities and their relationships for the restructuring operation

## Entities

### 1. Chapter

Represents a learning module in the textbook.

**Attributes**:
- `number` (integer): Chapter number (1-14)
- `title` (string): Human-readable chapter title (e.g., "ROS 2 Communication Patterns")
- `slug` (string): URL-friendly identifier (e.g., "ros2-communication-patterns")
- `directory_path` (string): Absolute path to chapter directory (e.g., `docs/chapters/chapter-03-ros2-communication-patterns/`)
- `old_number` (integer, optional): Previous chapter number if renumbered (e.g., 4 → 5)
- `status` (enum): `existing`, `new`, `renamed`, `renumbered`

**Required Files** (7 sections):
- `index.md`: Chapter overview
- `learning-objectives.md`: 3-5 measurable objectives
- `concepts.md`: Core concepts with diagrams
- `hands-on-lab.md`: Step-by-step practical exercise
- `exercises.md`: Practice problems (beginner/intermediate/advanced)
- `quiz.md`: 5-10 assessment questions
- `faqs.md`: Common questions (RAG-ready)

**Optional Files**:
- `code-examples.md`: Additional code samples
- `resources.md`: External references

**Relationships**:
- Has many `ContentFile` (7-9 files per chapter)
- Has many `CrossReference` (outgoing links to other chapters)
- Referenced by many `CrossReference` (incoming links from other chapters)
- Has one `NavigationEntry` in sidebar
- Has one `TranslationFile` per locale (e.g., Urdu)

**Validation Rules**:
- All 7 required files MUST exist
- Directory name MUST match pattern: `chapter-{number:02d}-{slug}/`
- Number MUST be unique across all chapters
- Title MUST be non-empty and descriptive

**State Transitions**:
```
existing → renamed (Chapter 3: title change only)
existing → renumbered (Chapters 4-13: number change)
new → existing (Chapter 4: creation)
```

### 2. ContentFile

Represents an individual markdown file within a chapter.

**Attributes**:
- `file_path` (string): Absolute path to file (e.g., `docs/chapters/chapter-03-ros2-communication-patterns/concepts.md`)
- `file_type` (enum): `index`, `learning-objectives`, `concepts`, `hands-on-lab`, `exercises`, `quiz`, `faqs`, `code-examples`, `resources`
- `chapter_number` (integer): Parent chapter number
- `frontmatter` (object): YAML metadata (title, description, sidebar_position, etc.)
- `content` (string): Markdown content body
- `word_count` (integer): Content length metric
- `has_code_blocks` (boolean): Contains code examples
- `has_diagrams` (boolean): Contains Mermaid diagrams

**Relationships**:
- Belongs to one `Chapter`
- Contains many `CrossReference` (links to other chapters)

**Validation Rules**:
- File MUST exist in parent chapter directory
- Frontmatter MUST be valid YAML
- Content MUST not contain placeholder text (e.g., "TODO", "[Placeholder]")
- Code blocks MUST be complete and runnable (for code-examples.md, hands-on-lab.md)

### 3. CrossReference

Represents an internal link from one chapter to another.

**Attributes**:
- `source_file` (string): File containing the link (e.g., `docs/chapters/chapter-03-ros2-communication-patterns/concepts.md`)
- `source_chapter` (integer): Chapter number containing the link
- `target_chapter` (integer): Referenced chapter number
- `target_path` (string): Link target (e.g., `../chapter-05-urdf-modeling/`)
- `link_text` (string): Display text for the link
- `line_number` (integer): Line in source file where link appears
- `link_type` (enum): `relative`, `absolute`, `sidebar_reference`

**Relationships**:
- Belongs to one source `Chapter`
- References one target `Chapter`
- Contained in one `ContentFile`

**Validation Rules**:
- Target chapter MUST exist
- Target path MUST resolve correctly
- Link MUST not be broken (404)

**Update Operations**:
- When target chapter renumbered: Update `target_chapter` and `target_path`
- When source chapter renumbered: Update `source_chapter` (path unchanged)

**Example**:
```markdown
Source: docs/chapters/chapter-03-ros2-communication-patterns/concepts.md
Link: [URDF Modeling](../chapter-05-urdf-modeling/)
Target: chapter-05-urdf-modeling (was chapter-04-urdf-modeling)
```

### 4. NavigationEntry

Represents an entry in the sidebar navigation (`sidebars.js`).

**Attributes**:
- `label` (string): Display text in sidebar (e.g., "ROS 2 Communication Patterns")
- `chapter_number` (integer): Associated chapter number
- `path` (string): Docusaurus path reference (e.g., `chapters/chapter-03-ros2-communication-patterns/index`)
- `position` (integer): Order in sidebar (1-14)
- `collapsed` (boolean): Whether category is collapsed by default
- `category_type` (enum): `doc`, `category`, `link`

**Relationships**:
- References one `Chapter`

**Validation Rules**:
- Path MUST match chapter directory structure
- Position MUST be sequential (no gaps)
- Label MUST match chapter title

**Update Operations**:
- When chapter renamed: Update `label` and `path`
- When chapter renumbered: Update `chapter_number` and `path`
- When chapter created: Insert new entry at correct position

**Example**:
```javascript
{
  type: 'category',
  label: 'Chapter 3: ROS 2 Communication Patterns',
  items: [
    'chapters/chapter-03-ros2-communication-patterns/index',
  ],
}
```

### 5. TranslationFile

Represents a translated version of content (Urdu).

**Attributes**:
- `locale` (string): Language code (e.g., "ur" for Urdu)
- `source_file` (string): Original English file path
- `translation_path` (string): Translated file path (e.g., `i18n/ur/docusaurus-plugin-content-docs/current/chapters/chapter-03-ros2-communication-patterns/concepts.md`)
- `sync_status` (enum): `synced`, `out_of_sync`, `missing`
- `last_updated` (datetime): Last translation update

**Relationships**:
- Mirrors one `ContentFile`
- Belongs to one `Chapter` (indirectly through ContentFile)

**Validation Rules**:
- Directory structure MUST mirror English structure
- File name MUST match source file name
- Frontmatter structure MUST match source

**Update Operations**:
- When chapter renamed: Update `translation_path` to match new directory
- When chapter renumbered: Update `translation_path` to match new number
- Mark as `out_of_sync` after restructuring (manual translation update needed)

## Entity Relationships Diagram

```mermaid
erDiagram
    Chapter ||--o{ ContentFile : contains
    Chapter ||--o{ CrossReference : "has outgoing"
    Chapter ||--o{ CrossReference : "receives incoming"
    Chapter ||--|| NavigationEntry : "appears in"
    Chapter ||--o{ TranslationFile : "translated to"
    ContentFile ||--o{ CrossReference : contains
    ContentFile ||--|| TranslationFile : "translated as"

    Chapter {
        int number PK
        string title
        string slug
        string directory_path
        int old_number
        enum status
    }

    ContentFile {
        string file_path PK
        enum file_type
        int chapter_number FK
        object frontmatter
        string content
        int word_count
        bool has_code_blocks
        bool has_diagrams
    }

    CrossReference {
        string source_file FK
        int source_chapter FK
        int target_chapter FK
        string target_path
        string link_text
        int line_number
        enum link_type
    }

    NavigationEntry {
        int chapter_number FK
        string label
        string path
        int position
        bool collapsed
        enum category_type
    }

    TranslationFile {
        string locale
        string source_file FK
        string translation_path PK
        enum sync_status
        datetime last_updated
    }
```

## Restructuring Operations

### Operation 1: Rename Chapter 3 (User Story 1)

**Affected Entities**:
- 1 Chapter (status: `existing` → `renamed`)
- 7-8 ContentFiles (update frontmatter titles)
- N CrossReferences (incoming links from other chapters need path updates)
- 1 NavigationEntry (update label and path)
- 7-8 TranslationFiles (update paths, mark `out_of_sync`)

**Steps**:
1. Update Chapter entity: `title` = "ROS 2 Communication Patterns", `slug` = "ros2-communication-patterns"
2. Rename directory: `git mv chapter-03-ros2-workspace chapter-03-ros2-communication-patterns`
3. Update ContentFile frontmatter: Change titles in all 7 files
4. Find CrossReferences: Search for links to `chapter-03-ros2-workspace`
5. Update CrossReferences: Replace with `chapter-03-ros2-communication-patterns`
6. Update NavigationEntry: Change label and path in `sidebars.js`
7. Update TranslationFiles: Rename directory in `i18n/ur/`, mark `out_of_sync`

### Operation 2: Create Chapter 4 (User Story 2)

**Affected Entities**:
- 1 Chapter (status: `new`)
- 7 ContentFiles (create all required files)
- 0 CrossReferences initially (may add later)
- 1 NavigationEntry (insert at position 4)
- 7 TranslationFiles (defer to translation phase)

**Steps**:
1. Create Chapter entity: `number` = 4, `title` = "ROS 2 Workspace & Build System", `status` = `new`
2. Create directory: `mkdir docs/chapters/chapter-04-ros2-workspace-build-system`
3. Create ContentFiles: Generate all 7 required files with complete content
4. Validate content: Check for placeholders, test code examples
5. Create NavigationEntry: Add to `sidebars.js` at position 4
6. Defer TranslationFiles: Mark for future translation phase

### Operation 3: Renumber Chapters 4-13 (User Story 3)

**Affected Entities**:
- 10 Chapters (status: `existing` → `renumbered`)
- 70-80 ContentFiles (no content changes, path updates only)
- M CrossReferences (all links to/from renumbered chapters)
- 10 NavigationEntries (update paths)
- 70-80 TranslationFiles (update paths, mark `out_of_sync`)

**Steps** (for each chapter 4→5, 5→6, ..., 13→14):
1. Update Chapter entity: `old_number` = current, `number` = current + 1
2. Rename directory: `git mv chapter-{old}-{slug} chapter-{new}-{slug}`
3. Find CrossReferences: Search for links to `chapter-{old}-`
4. Update CrossReferences: Replace with `chapter-{new}-`
5. Update NavigationEntry: Change path in `sidebars.js`
6. Update TranslationFiles: Rename directory in `i18n/ur/`, mark `out_of_sync`

## Validation Queries

### Check All Chapters Have 7 Required Files
```bash
for dir in docs/chapters/chapter-*/; do
  count=$(ls "$dir"/*.md 2>/dev/null | wc -l)
  if [ $count -lt 7 ]; then
    echo "ERROR: $dir has only $count files (need 7)"
  fi
done
```

### Find All Cross-References to a Chapter
```bash
rg '\[.*\]\(.*chapter-04-.*\)' docs/chapters/ --type md
```

### Verify Sequential Chapter Numbering
```bash
ls -d docs/chapters/chapter-*/ | sed 's/.*chapter-\([0-9]*\)-.*/\1/' | sort -n | uniq -c
```

### Check for Broken Links (Docusaurus)
```bash
npm run build  # Fails if internal links broken
```

## Summary

This data model defines 5 core entities (Chapter, ContentFile, CrossReference, NavigationEntry, TranslationFile) and their relationships. The restructuring operations affect all entities in coordinated ways, requiring careful sequencing to maintain consistency. Validation queries ensure data integrity at each step.
