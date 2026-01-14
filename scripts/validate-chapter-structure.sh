#!/bin/bash
# validate-chapter-structure.sh
# Validates that a chapter has all 7 required files

CHAPTER_DIR="${1:-.}"

echo "Validating chapter structure in: $CHAPTER_DIR"

REQUIRED_FILES=(
    "index.md"
    "learning-objectives.md"
    "concepts.md"
    "hands-on-lab.md"
    "exercises.md"
    "quiz.md"
    "faqs.md"
)

MISSING_FILES=()
FOUND_COUNT=0

for file in "${REQUIRED_FILES[@]}"; do
    if [ -f "$CHAPTER_DIR/$file" ]; then
        echo "✓ Found: $file"
        ((FOUND_COUNT++))
    else
        echo "✗ Missing: $file"
        MISSING_FILES+=("$file")
    fi
done

echo ""
echo "Summary: $FOUND_COUNT/7 required files found"

if [ ${#MISSING_FILES[@]} -eq 0 ]; then
    echo "✅ Chapter structure is valid"
    exit 0
else
    echo "❌ Chapter structure is incomplete"
    echo "Missing files: ${MISSING_FILES[*]}"
    exit 1
fi
