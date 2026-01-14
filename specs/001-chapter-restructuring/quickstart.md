# Quickstart: Chapter Restructuring Validation

**Feature**: Chapter Restructuring (Path A)
**Date**: 2026-01-14
**Purpose**: Step-by-step validation guide to verify restructuring completed successfully

## Prerequisites

- Git repository with all changes committed
- Node.js 18.0+ installed
- Docusaurus dependencies installed (`npm install`)

## Validation Steps

### Step 1: Verify Chapter 3 Renamed Correctly

**Objective**: Confirm Chapter 3 directory and content reflect "ROS 2 Communication Patterns"

**Commands**:
```bash
# Check directory exists with new name
ls -la docs/chapters/chapter-03-ros2-communication-patterns/

# Verify all 7 required files present
ls docs/chapters/chapter-03-ros2-communication-patterns/*.md

# Check title in index.md
head -n 10 docs/chapters/chapter-03-ros2-communication-patterns/index.md
```

**Expected Results**:
- ✅ Directory `chapter-03-ros2-communication-patterns/` exists
- ✅ Old directory `chapter-03-ros2-workspace/` does NOT exist
- ✅ All 7 files present: index.md, learning-objectives.md, concepts.md, hands-on-lab.md, exercises.md, quiz.md, faqs.md
- ✅ Title in index.md contains "Communication Patterns" or "Topics and Services"
- ✅ Content discusses publishers, subscribers, services, actions (not workspace setup)

**Failure Recovery**:
```bash
# If directory not renamed
git mv docs/chapters/chapter-03-ros2-workspace docs/chapters/chapter-03-ros2-communication-patterns

# If title not updated
# Manually edit index.md and other files to update titles
```

---

### Step 2: Verify Chapter 4 Created with All 7 Sections

**Objective**: Confirm new Chapter 4 exists with complete workspace content

**Commands**:
```bash
# Check directory exists
ls -la docs/chapters/chapter-04-ros2-workspace-build-system/

# Count files (should be 7 or 8)
ls docs/chapters/chapter-04-ros2-workspace-build-system/*.md | wc -l

# Check content length (concepts.md should be 600+ lines)
wc -l docs/chapters/chapter-04-ros2-workspace-build-system/concepts.md

# Verify no placeholder text
grep -i "TODO\|placeholder\|coming soon" docs/chapters/chapter-04-ros2-workspace-build-system/*.md
```

**Expected Results**:
- ✅ Directory `chapter-04-ros2-workspace-build-system/` exists
- ✅ 7-8 markdown files present (7 required + optional code-examples.md)
- ✅ concepts.md has 600+ lines
- ✅ No placeholder text found (grep returns empty)
- ✅ hands-on-lab.md contains step-by-step workspace creation instructions
- ✅ Code examples are complete with imports and expected outputs

**Content Validation Checklist**:
- [ ] Learning objectives use Bloom's taxonomy verbs (create, build, configure, etc.)
- [ ] Concepts include Mermaid diagram of workspace structure
- [ ] Hands-on lab has 5+ steps with expected outputs
- [ ] Exercises span beginner/intermediate/advanced levels
- [ ] Quiz has 5-10 questions with explanations
- [ ] FAQs in Q&A format (RAG-ready)
- [ ] All code examples tested and runnable

**Failure Recovery**:
```bash
# If directory missing
mkdir -p docs/chapters/chapter-04-ros2-workspace-build-system

# If files missing, create from template
# (Requires content generation - see implementation tasks)
```

---

### Step 3: Verify Chapters 5-14 Renumbered Correctly

**Objective**: Confirm chapters 4-13 renamed to 5-14 with sequential numbering

**Commands**:
```bash
# List all chapter directories in order
ls -d docs/chapters/chapter-*/ | sort

# Verify sequential numbering (should show 01, 02, 03, 04, 05...14)
ls -d docs/chapters/chapter-*/ | sed 's/.*chapter-\([0-9]*\)-.*/\1/' | sort -n

# Check specific renamed chapters
ls -la docs/chapters/chapter-05-urdf-modeling/        # Was chapter-04
ls -la docs/chapters/chapter-06-gazebo-simulation/    # Was chapter-05
ls -la docs/chapters/chapter-14-capstone-project/     # Was chapter-13
```

**Expected Results**:
- ✅ Chapters numbered sequentially: 01, 02, 03, 04, 05, 06, 07, 08, 09, 10, 11, 12, 13, 14
- ✅ No gaps in numbering
- ✅ No duplicate numbers
- ✅ Old chapter-04-urdf-modeling renamed to chapter-05-urdf-modeling
- ✅ Old chapter-13-capstone-project renamed to chapter-14-capstone-project

**Failure Recovery**:
```bash
# If chapter not renumbered, use git mv
git mv docs/chapters/chapter-04-urdf-modeling docs/chapters/chapter-05-urdf-modeling

# Repeat for all chapters 4-13
```

---

### Step 4: Verify All Internal Links Resolve (Zero 404s)

**Objective**: Confirm all cross-references updated to new chapter numbers

**Commands**:
```bash
# Find all chapter references in markdown files
rg 'chapter-\d{2}-' docs/chapters/ --type md

# Check for references to old chapter numbers (should be empty)
rg 'chapter-04-urdf-modeling' docs/chapters/ --type md
rg 'chapter-03-ros2-workspace' docs/chapters/ --type md

# Start dev server and manually test links
npm start
# Navigate to chapters and click internal links
```

**Expected Results**:
- ✅ No references to old chapter paths (chapter-03-ros2-workspace, old chapter-04, etc.)
- ✅ All references use new chapter numbers (chapter-03-ros2-communication-patterns, chapter-05-urdf-modeling, etc.)
- ✅ Clicking internal links navigates correctly (no 404 errors)
- ✅ Dev server hot reloads without errors

**Manual Testing**:
1. Navigate to Chapter 3 (Communication Patterns)
2. Click any internal links to other chapters
3. Verify destination chapter loads correctly
4. Repeat for Chapters 4-14

**Failure Recovery**:
```bash
# Find and replace old chapter references
rg 'chapter-04-urdf-modeling' docs/chapters/ -l | xargs sed -i 's/chapter-04-urdf-modeling/chapter-05-urdf-modeling/g'

# Repeat for all renamed chapters
```

---

### Step 5: Verify Build Succeeds (npm run build)

**Objective**: Confirm Docusaurus build completes without errors

**Commands**:
```bash
# Clean build cache
npm run clear

# Run production build
npm run build

# Check exit code
echo $?  # Should be 0
```

**Expected Results**:
- ✅ Build completes successfully
- ✅ Exit code is 0
- ✅ No broken link errors in output
- ✅ No missing file errors
- ✅ Build directory created: `build/`

**Build Output Validation**:
```bash
# Check build output structure
ls -la build/

# Verify chapter pages generated
ls build/docs/chapter-03-ros2-communication-patterns/
ls build/docs/chapter-04-ros2-workspace-build-system/
ls build/docs/chapter-05-urdf-modeling/
```

**Failure Recovery**:
```bash
# If build fails, check error messages
npm run build 2>&1 | tee build-errors.log

# Common issues:
# - Broken links: Fix in markdown files
# - Missing files: Create missing content
# - Invalid frontmatter: Fix YAML syntax
```

---

### Step 6: Verify Sidebar Navigation Correct

**Objective**: Confirm `sidebars.js` reflects new chapter structure

**Commands**:
```bash
# Check sidebars.js for chapter references
cat sidebars.js | grep -A 2 "chapter-03"
cat sidebars.js | grep -A 2 "chapter-04"
cat sidebars.js | grep -A 2 "chapter-05"

# Verify no old chapter paths
grep "chapter-03-ros2-workspace" sidebars.js
grep "chapter-04-urdf-modeling" sidebars.js  # Should be chapter-05 now
```

**Expected Results**:
- ✅ Chapter 3 entry: `chapters/chapter-03-ros2-communication-patterns/index`
- ✅ Chapter 4 entry: `chapters/chapter-04-ros2-workspace-build-system/index`
- ✅ Chapter 5 entry: `chapters/chapter-05-urdf-modeling/index` (was chapter-04)
- ✅ No references to old chapter paths
- ✅ Chapters appear in correct order (1, 2, 3, 4, 5...14)

**Visual Validation**:
```bash
# Start dev server
npm start

# Open browser to http://localhost:3000
# Check sidebar shows:
# - Chapter 3: ROS 2 Communication Patterns
# - Chapter 4: ROS 2 Workspace & Build System
# - Chapter 5: URDF Modeling
# - ... (sequential through Chapter 14)
```

**Failure Recovery**:
```bash
# Manually edit sidebars.js to update chapter paths
# Example:
# OLD: 'chapters/chapter-04-urdf-modeling/index'
# NEW: 'chapters/chapter-05-urdf-modeling/index'
```

---

### Step 7: Verify Git History Preserved

**Objective**: Confirm file history traceable through renames

**Commands**:
```bash
# Check history for renamed Chapter 3
git log --follow --oneline docs/chapters/chapter-03-ros2-communication-patterns/concepts.md

# Check history for renumbered Chapter 5 (was 4)
git log --follow --oneline docs/chapters/chapter-05-urdf-modeling/index.md

# Verify rename operations in recent commits
git log --stat --follow -5 docs/chapters/chapter-05-urdf-modeling/
```

**Expected Results**:
- ✅ `git log --follow` shows history before rename
- ✅ Rename operations visible in git log (e.g., "rename chapter-04 to chapter-05")
- ✅ File blame works correctly (`git blame <file>`)
- ✅ No history loss (can trace back to original commits)

**Verification**:
```bash
# Pick a file that existed before restructuring
# Check if you can see commits from before the rename
git log --follow docs/chapters/chapter-05-urdf-modeling/concepts.md | tail -n 20

# Should show commits from when it was chapter-04
```

**Failure Recovery**:
- If history lost: Cannot recover (must use git reflog and revert)
- Prevention: Always use `git mv` for renames, never manual copy/delete

---

## Complete Validation Checklist

Run all steps in order and check off:

- [ ] Step 1: Chapter 3 renamed to "ROS 2 Communication Patterns"
- [ ] Step 2: Chapter 4 created with all 7 sections and complete content
- [ ] Step 3: Chapters 5-14 renumbered sequentially (was 4-13)
- [ ] Step 4: All internal links resolve (zero 404 errors)
- [ ] Step 5: Build succeeds (`npm run build` exits 0)
- [ ] Step 6: Sidebar navigation shows correct chapter order and titles
- [ ] Step 7: Git history preserved for all renamed files

## Success Criteria

All 7 validation steps MUST pass before marking restructuring complete.

**If any step fails**:
1. Review failure recovery steps for that section
2. Fix the issue
3. Re-run validation from Step 1
4. Do NOT proceed to next phase until all steps pass

## Post-Validation

After all steps pass:

1. **Commit changes**:
   ```bash
   git add .
   git commit -m "feat: restructure chapters (Path A) - rename Ch3, create Ch4, renumber 4-13→5-14"
   ```

2. **Update README** (if contains chapter examples):
   ```bash
   # Check if README references old chapter numbers
   grep "chapter-04" README.md
   # Update if needed
   ```

3. **Document translation updates needed**:
   ```bash
   # Create issue or note for Urdu translation updates
   echo "Translation updates needed for i18n/ur/ directory" > TRANSLATION-TODO.md
   ```

4. **Deploy** (optional):
   ```bash
   npm run build
   npm run serve  # Test production build locally
   # Deploy to GitHub Pages if ready
   ```

## Troubleshooting

### Build Fails with "Cannot resolve link"
- **Cause**: Broken internal link
- **Fix**: Find and update the link to new chapter path
- **Command**: `rg '<broken-path>' docs/chapters/ -l`

### Sidebar Shows Wrong Chapter Order
- **Cause**: `sidebars.js` not updated
- **Fix**: Manually edit `sidebars.js` to match new structure
- **Verify**: Restart dev server and check sidebar

### Git History Not Showing
- **Cause**: Used copy/delete instead of `git mv`
- **Fix**: Cannot recover - use `git mv` for future renames
- **Prevention**: Always use `git mv` for file operations

### Chapter 4 Content Incomplete
- **Cause**: Content generation not finished
- **Fix**: Complete all 7 sections following constitution principles
- **Verify**: Run content quality checklist (Step 2)

## Quick Validation Script

```bash
#!/bin/bash
# quick-validate.sh - Run all validation checks

echo "=== Chapter Restructuring Validation ==="

# Step 1: Check Chapter 3
echo "Step 1: Checking Chapter 3..."
[ -d "docs/chapters/chapter-03-ros2-communication-patterns" ] && echo "✅ Chapter 3 renamed" || echo "❌ Chapter 3 NOT renamed"

# Step 2: Check Chapter 4
echo "Step 2: Checking Chapter 4..."
[ -d "docs/chapters/chapter-04-ros2-workspace-build-system" ] && echo "✅ Chapter 4 created" || echo "❌ Chapter 4 NOT created"
file_count=$(ls docs/chapters/chapter-04-ros2-workspace-build-system/*.md 2>/dev/null | wc -l)
[ "$file_count" -ge 7 ] && echo "✅ Chapter 4 has $file_count files" || echo "❌ Chapter 4 only has $file_count files (need 7)"

# Step 3: Check renumbering
echo "Step 3: Checking renumbering..."
[ -d "docs/chapters/chapter-05-urdf-modeling" ] && echo "✅ Chapter 5 exists (was 4)" || echo "❌ Chapter 5 NOT found"
[ -d "docs/chapters/chapter-14-capstone-project" ] && echo "✅ Chapter 14 exists (was 13)" || echo "❌ Chapter 14 NOT found"

# Step 4: Check for old references
echo "Step 4: Checking for old references..."
old_refs=$(rg 'chapter-03-ros2-workspace|chapter-04-urdf-modeling' docs/chapters/ --type md -c | awk -F: '{sum+=$2} END {print sum}')
[ "$old_refs" = "" ] || [ "$old_refs" = "0" ] && echo "✅ No old references found" || echo "❌ Found $old_refs old references"

# Step 5: Check build
echo "Step 5: Running build..."
npm run build > /dev/null 2>&1 && echo "✅ Build succeeded" || echo "❌ Build failed"

echo "=== Validation Complete ==="
```

Save as `quick-validate.sh`, make executable (`chmod +x quick-validate.sh`), and run after restructuring.
