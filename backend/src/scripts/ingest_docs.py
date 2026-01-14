"""Markdown document ingestion script.

This script scans the docs/ directory, extracts markdown files with metadata,
and prepares them for chunking and embedding generation.
"""

import os
import re
import json
from pathlib import Path
from typing import List, Dict, Any, Optional
from datetime import datetime
import logging

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


class DocumentIngester:
    """Ingests markdown documents from the docs directory.

    Attributes:
        docs_dir: Path to the docs directory
        output_dir: Path to store processed documents
    """

    def __init__(self, docs_dir: str = "../../docs", output_dir: str = "./data/processed"):
        """Initialize document ingester.

        Args:
            docs_dir: Path to the docs directory
            output_dir: Path to store processed documents
        """
        self.docs_dir = Path(docs_dir)
        self.output_dir = Path(output_dir)
        self.output_dir.mkdir(parents=True, exist_ok=True)

    def extract_frontmatter(self, content: str) -> tuple[Dict[str, Any], str]:
        """Extract YAML frontmatter from markdown content.

        Args:
            content: Markdown file content

        Returns:
            Tuple of (frontmatter dict, content without frontmatter)
        """
        frontmatter = {}
        body = content

        # Check for YAML frontmatter
        if content.startswith("---"):
            parts = content.split("---", 2)
            if len(parts) >= 3:
                frontmatter_text = parts[1].strip()
                body = parts[2].strip()

                # Parse YAML frontmatter (simple key-value parsing)
                for line in frontmatter_text.split("\n"):
                    if ":" in line:
                        key, value = line.split(":", 1)
                        frontmatter[key.strip()] = value.strip().strip('"').strip("'")

        return frontmatter, body

    def extract_chapter_info(self, file_path: Path) -> Dict[str, str]:
        """Extract chapter information from file path.

        Args:
            file_path: Path to the markdown file

        Returns:
            Dict with chapter_name, section_title, page_url
        """
        # Extract chapter from path (e.g., docs/chapters/chapter-02-ros2-architecture/index.md)
        parts = file_path.parts

        chapter_name = "Unknown Chapter"
        section_title = "Unknown Section"

        # Find chapter directory
        for i, part in enumerate(parts):
            if part.startswith("chapter-"):
                # Extract chapter number and name
                match = re.match(r"chapter-(\d+)-(.+)", part)
                if match:
                    chapter_num = match.group(1)
                    chapter_slug = match.group(2).replace("-", " ").title()
                    chapter_name = f"Chapter {chapter_num}: {chapter_slug}"

                # Check if there's a section subdirectory
                if i + 1 < len(parts) and parts[i + 1] != "index.md":
                    section_title = parts[i + 1].replace("-", " ").title()
                break

        # Generate page URL (relative to docs root)
        relative_path = file_path.relative_to(self.docs_dir)
        page_url = f"/docs/{relative_path.parent}".replace("\\", "/")

        return {
            "chapter_name": chapter_name,
            "section_title": section_title,
            "page_url": page_url
        }

    def process_markdown_file(self, file_path: Path) -> Optional[Dict[str, Any]]:
        """Process a single markdown file.

        Args:
            file_path: Path to the markdown file

        Returns:
            Dict with document metadata and content, or None if processing fails
        """
        try:
            # Read file content
            with open(file_path, "r", encoding="utf-8") as f:
                content = f.read()

            # Extract frontmatter and body
            frontmatter, body = self.extract_frontmatter(content)

            # Extract chapter info from path
            chapter_info = self.extract_chapter_info(file_path)

            # Build document metadata
            document = {
                "file_path": str(file_path),
                "chapter_name": frontmatter.get("title", chapter_info["chapter_name"]),
                "section_title": chapter_info["section_title"],
                "page_url": chapter_info["page_url"],
                "content": body,
                "word_count": len(body.split()),
                "processed_at": datetime.utcnow().isoformat(),
                "metadata": frontmatter
            }

            return document

        except Exception as e:
            logger.error(f"Failed to process {file_path}: {str(e)}")
            return None

    def scan_docs_directory(self) -> List[Dict[str, Any]]:
        """Scan docs directory and process all markdown files.

        Returns:
            List of processed documents
        """
        documents = []

        # Find all markdown files
        markdown_files = list(self.docs_dir.rglob("*.md"))
        logger.info(f"Found {len(markdown_files)} markdown files")

        for file_path in markdown_files:
            # Skip certain files
            if any(skip in str(file_path) for skip in ["node_modules", ".git", "README"]):
                continue

            document = self.process_markdown_file(file_path)
            if document:
                documents.append(document)
                logger.info(f"Processed: {document['chapter_name']} - {document['section_title']}")

        return documents

    def save_documents(self, documents: List[Dict[str, Any]]) -> str:
        """Save processed documents to JSON file.

        Args:
            documents: List of processed documents

        Returns:
            Path to the saved file
        """
        output_file = self.output_dir / "documents.json"

        with open(output_file, "w", encoding="utf-8") as f:
            json.dump(documents, f, indent=2, ensure_ascii=False)

        logger.info(f"Saved {len(documents)} documents to {output_file}")
        return str(output_file)

    def run(self) -> str:
        """Run the document ingestion pipeline.

        Returns:
            Path to the saved documents file
        """
        logger.info("Starting document ingestion...")

        # Scan and process documents
        documents = self.scan_docs_directory()

        # Save to file
        output_file = self.save_documents(documents)

        logger.info(f"Document ingestion complete. Processed {len(documents)} documents.")
        return output_file


def main():
    """Main entry point for document ingestion."""
    ingester = DocumentIngester()
    output_file = ingester.run()
    print(f"Documents saved to: {output_file}")


if __name__ == "__main__":
    main()
