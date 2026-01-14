# Research: Chapter Restructuring (Path A)

**Feature**: Chapter Restructuring
**Date**: 2026-01-14
**Purpose**: Resolve technical unknowns and establish best practices for restructuring

## 1. Docusaurus Directory Renaming Best Practices

### Decision
Use `git mv` for all directory renames to preserve history. Docusaurus automatically handles directory structure changes through its file-based routing system.

### Rationale
- Docusaurus generates routes from file paths automatically
- No manual route configuration needed for chapter directories
- `git mv` preserves file history for blame and log operations
- Build cache invalidates automatically on directory changes

### Alternatives Considered
- Manual copy/delete: Rejected (loses git history)
- Symbolic links: Rejected (complicates structure, not portable)
- Docusaurus redirects plugin: Rejected (adds complexity, not needed for internal restructuring)

### Implementation Details
- Directory renames update URLs automatically (e.g., `/docs/chapter-03-ros2-workspace/` → `/docs/chapter-03-ros2-communication-patterns/`)
- Sidebar configuration in `sidebars.js` must be updated manually
- Internal markdown links must be updated manually (Docusaurus doesn't auto-update)
- Build cache clears automatically on next build

### Impact on Build Cache and Hot Reload
- Development server (`npm start`) detects directory changes and hot reloads
- Build cache (`node_modules/.cache`) invalidates on structure changes
- First build after restructuring may take longer (cache rebuild)
- Subsequent builds return to normal speed

### URL Structure Changes
- Old URLs: `/docs/chapter-04-urdf-modeling/` → New URLs: `/docs/chapter-05-urdf-modeling/`
- No automatic redirects (Docusaurus limitation without plugin)
- External bookmarks will break (acceptable one-time cost per spec)

## 2. Git History Preservation

### Decision
Use `git mv` command exclusively for all file and directory operations. Verify history preservation using `git log --follow`.

### Rationale
- `git mv` is the standard Git command for preserving history
- Git tracks renames automatically when using `git mv`
- `--follow` flag allows tracing file history through renames
- Batch operations can be scripted while maintaining history

### Alternatives Considered
- Manual rename + `git add`: Rejected (Git may not detect as rename)
- Copy + delete: Rejected (completely loses history)
- Git filter-branch: Rejected (overkill for simple renames)

### Batch Renaming Strategy
```bash
# Rename in reverse order (13→14, 12→13, ..., 4→5) to avoid conflicts
for i in {13..4}; do
  old_num=$(printf "%02d" $i)
  new_num=$(printf "%02d" $((i + 1)))
  git mv "docs/chapters/chapter-${old_num}-*" "docs/chapters/chapter-${new_num}-*"
done
```

### Verification Methods
- `git log --follow <file>`: Traces file history through renames
- `git log --stat --follow <file>`: Shows rename operations
- `git blame <file>`: Attributes lines to original commits (works through renames)
- Test on sample file before bulk operation

### Best Practices
- Commit renames separately from content changes
- Use descriptive commit messages: "refactor: rename chapter-04 to chapter-05"
- Verify history after each rename batch
- Keep rename commits atomic (one logical change per commit)

## 3. Cross-Reference Update Strategies

### Decision
Use combination of automated grep search and manual verification. Regex pattern: `\[.*\]\(.*chapter-(\d{2})-.*\)` to find markdown links.

### Rationale
- Grep/ripgrep efficiently finds all markdown links
- Regex captures chapter numbers for targeted updates
- Manual verification prevents false positives (e.g., external links)
- Docusaurus doesn't provide built-in link rewriting

### Alternatives Considered
- Fully automated find/replace: Rejected (risk of false positives)
- Manual search only: Rejected (error-prone, time-consuming)
- Custom script: Rejected (overkill for one-time operation)

### Tools for Finding Internal Links
- **ripgrep (rg)**: Fast, supports regex, respects .gitignore
  ```bash
  rg '\[.*\]\(.*chapter-\d{2}-.*\)' docs/chapters/ --type md
  ```
- **grep**: Standard Unix tool, widely available
  ```bash
  grep -r '\[.*\](.*chapter-[0-9][0-9]-' docs/chapters/
  ```
- **VS Code search**: GUI option with preview

### Regex Patterns for Chapter References
- Markdown links: `\[.*\]\(.*chapter-(\d{2})-.*\)`
- Relative paths: `\.\./chapter-(\d{2})-`
- Absolute paths: `/docs/chapters/chapter-(\d{2})-`
- Sidebar references: `'chapters/chapter-(\d{2})-`

### Update Approach
1. **Discovery Phase**: Run grep to find all chapter references
2. **Categorization**: Group by reference type (markdown links, sidebar, config)
3. **Automated Update**: Use sed for bulk replacements with verification
4. **Manual Verification**: Review each change for correctness
5. **Validation**: Run build and link checker

### Example Update Commands
```bash
# Find all chapter-04 references
rg 'chapter-04' docs/chapters/ sidebars.js README.md

# Replace chapter-04 with chapter-05 (after verification)
sed -i 's/chapter-04-urdf-modeling/chapter-05-urdf-modeling/g' <file>
```

## 4. ROS 2 Workspace Content Structure

### Decision
Structure Chapter 4 content around three core concepts: workspace anatomy, colcon build system, and package management. Use hands-on lab to create a complete workspace from scratch.

### Rationale
- Workspace anatomy is foundational (students must understand src/, build/, install/, log/)
- colcon is the standard ROS 2 build tool (replaces catkin from ROS 1)
- Package management ties workspace to practical development
- Hands-on approach reinforces learning (constitution principle IV)

### ROS 2 Workspace Concepts

#### Workspace Anatomy
- **src/**: Source code for packages (user-editable)
- **build/**: Intermediate build files (generated, not committed)
- **install/**: Installed packages ready for use (generated)
- **log/**: Build and runtime logs (generated)

#### Colcon Build System
- **Commands**: `colcon build`, `colcon test`, `colcon list`
- **Options**: `--packages-select`, `--symlink-install`, `--cmake-args`
- **Workflow**: Source setup → build → source install → run
- **Best practices**: Use `--symlink-install` for development, selective builds for large workspaces

#### Package Structure (package.xml)
- **Metadata**: name, version, description, maintainer, license
- **Dependencies**: `<depend>`, `<build_depend>`, `<exec_depend>`, `<test_depend>`
- **Build type**: `<buildtool_depend>ament_cmake</buildtool_depend>` or `ament_python`
- **Export**: Package-specific exports (plugins, launch files)

### Content Outline for Chapter 4

**Learning Objectives** (3-5 measurable):
1. Create a ROS 2 workspace with proper directory structure
2. Build packages using colcon with appropriate options
3. Configure package.xml with correct dependencies
4. Source workspace setup files to use installed packages
5. Organize multi-package projects in a single workspace

**Concepts** (600+ lines):
- Workspace directory structure (with Mermaid diagram)
- Overlay vs underlay workspaces
- colcon build system architecture
- Package manifest (package.xml) structure
- CMakeLists.txt basics for ROS 2
- Python package setup (setup.py, setup.cfg)
- Workspace sourcing and environment variables

**Hands-on Lab**:
- Step 1: Create workspace directory structure
- Step 2: Create a simple Python package
- Step 3: Write package.xml with dependencies
- Step 4: Build workspace with colcon
- Step 5: Source install setup and test package
- Expected output at each step

**Code Examples**:
- Workspace creation commands
- package.xml templates (Python and C++)
- CMakeLists.txt template
- setup.py template
- colcon build commands with options

**Exercises** (beginner/intermediate/advanced):
- Beginner: Create workspace and build single package
- Intermediate: Create multi-package workspace with dependencies
- Advanced: Configure custom build options and troubleshoot build errors

**Quiz** (5-10 questions):
- What are the four main directories in a ROS 2 workspace?
- When should you use `--symlink-install`?
- What's the difference between `<depend>` and `<build_depend>`?
- How do you source a workspace?
- What happens if you don't source the install setup?

**FAQs**:
- Why do I need separate build/ and install/ directories?
- Can I have multiple workspaces?
- How do I add a package from another workspace?
- What's the difference between ament_cmake and ament_python?
- How do I clean my workspace?

### Best Practices for Workspace Organization
- One workspace per project or related set of packages
- Keep src/ under version control, ignore build/, install/, log/
- Use descriptive package names (e.g., `my_robot_description`, not `pkg1`)
- Document dependencies in README
- Use workspace overlays for testing without affecting base installation

## 5. Link Validation Tools

### Decision
Use Docusaurus built-in build validation as primary tool, supplemented by manual link checking during development.

### Rationale
- `npm run build` fails on broken internal links (built-in validation)
- Catches most issues without additional tools
- Fast feedback during development
- No external dependencies needed

### Alternatives Considered
- markdown-link-check: Useful but requires npm install, slower
- broken-link-checker: Checks external links (not needed for internal restructuring)
- Custom script: Overkill for one-time operation

### Docusaurus Built-in Link Checking
- **Behavior**: Build fails if internal markdown links are broken
- **Coverage**: Checks all `.md` files in `docs/` directory
- **Limitations**: Doesn't check external links, doesn't validate anchors
- **Usage**: `npm run build` (exit code 1 on broken links)

### External Tools (Optional)

#### markdown-link-check
```bash
npm install -g markdown-link-check
find docs/chapters -name "*.md" -exec markdown-link-check {} \;
```
- Pros: Checks both internal and external links
- Cons: Slower, requires installation, may have false positives

#### broken-link-checker
```bash
npm install -g broken-link-checker
blc http://localhost:3000 -ro
```
- Pros: Checks rendered site, finds runtime issues
- Cons: Requires running dev server, checks external links (slow)

### Validation Strategy
1. **During Development**: Run `npm start` and manually test navigation
2. **After Each Phase**: Run `npm run build` to catch broken links
3. **Before Commit**: Full build validation + manual spot checks
4. **CI/CD**: Automated build in GitHub Actions (already configured)

### CI/CD Integration
- Existing GitHub Actions workflow runs `npm run build`
- Fails PR if build fails (includes link validation)
- No additional configuration needed

## Summary of Decisions

| Area | Decision | Rationale |
|------|----------|-----------|
| Directory Renaming | Use `git mv` exclusively | Preserves history, Docusaurus auto-handles |
| Batch Renaming | Reverse order (13→14 down to 4→5) | Avoids naming conflicts |
| History Verification | `git log --follow` | Standard Git method |
| Link Discovery | ripgrep with regex | Fast, accurate, respects .gitignore |
| Link Updates | Automated sed + manual verification | Balance speed and accuracy |
| Workspace Content | Anatomy + colcon + packages | Covers essential concepts |
| Content Structure | 600+ lines concepts, hands-on lab | Matches existing chapter quality |
| Link Validation | Docusaurus build + manual checks | Built-in, fast, sufficient |

## Open Questions

None - all technical unknowns resolved.

## Next Steps

Proceed to Phase 1: Generate data-model.md and quickstart.md based on these research findings.
