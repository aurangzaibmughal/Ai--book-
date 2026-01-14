#!/bin/bash
# find-chapter-links.sh
# Finds all chapter references in markdown files

echo "Finding all chapter references in docs/chapters/"
echo "================================================"
echo ""

# Use ripgrep to find chapter references
rg 'chapter-\d{2}-' docs/chapters/ --type md --no-heading --line-number

echo ""
echo "Search complete"
