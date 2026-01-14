#!/bin/bash
# update-chapter-refs.sh
# Helper script for batch updating chapter references

OLD_REF="$1"
NEW_REF="$2"

if [ -z "$OLD_REF" ] || [ -z "$NEW_REF" ]; then
    echo "Usage: $0 <old-chapter-ref> <new-chapter-ref>"
    echo "Example: $0 chapter-04-urdf-modeling chapter-05-urdf-modeling"
    exit 1
fi

echo "Updating references from '$OLD_REF' to '$NEW_REF'"
echo "================================================"
echo ""

# Find all files containing the old reference
FILES=$(rg "$OLD_REF" docs/chapters/ --type md --files-with-matches)

if [ -z "$FILES" ]; then
    echo "No files found containing '$OLD_REF'"
    exit 0
fi

echo "Files to update:"
echo "$FILES"
echo ""

# Update each file
for file in $FILES; do
    echo "Updating: $file"
    sed -i "s|$OLD_REF|$NEW_REF|g" "$file"
done

echo ""
echo "✅ Update complete"
