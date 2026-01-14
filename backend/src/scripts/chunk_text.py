"""Text chunking utility for splitting documents into manageable segments.

This script chunks text into segments with overlap, preserving markdown structure
and ensuring chunks stay within token limits.
"""

import json
import re
from pathlib import Path
from typing import List, Dict, Any
import logging

try:
    import tiktoken
except ImportError:
    tiktoken = None
    logging.warning("tiktoken not installed. Using approximate token counting.")

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


class TextChunker:
    """Chunks text into segments with token limits and overlap.

    Attributes:
        chunk_size: Maximum tokens per chunk
        chunk_overlap: Number of overlapping tokens between chunks
        encoding: Tiktoken encoding for token counting
    """

    def __init__(self, chunk_size: int = 512, chunk_overlap: int = 50):
        """Initialize text chunker.

        Args:
            chunk_size: Maximum tokens per chunk
            chunk_overlap: Number of overlapping tokens between chunks
        """
        self.chunk_size = chunk_size
        self.chunk_overlap = chunk_overlap

        # Initialize tiktoken encoding
        if tiktoken:
            self.encoding = tiktoken.get_encoding("cl100k_base")
        else:
            self.encoding = None

    def count_tokens(self, text: str) -> int:
        """Count tokens in text.

        Args:
            text: Text to count tokens for

        Returns:
            Number of tokens
        """
        if self.encoding:
            return len(self.encoding.encode(text))
        else:
            # Approximate: 1 token ≈ 4 characters
            return len(text) // 4

    def split_by_markdown_structure(self, text: str) -> List[str]:
        """Split text by markdown headers while preserving structure.

        Args:
            text: Markdown text to split

        Returns:
            List of text segments
        """
        # Split by headers (##, ###, etc.)
        segments = re.split(r'\n(#{2,6}\s+.+)\n', text)

        # Reconstruct segments with headers
        result = []
        current_segment = ""

        for i, segment in enumerate(segments):
            if segment.strip():
                if segment.startswith("#"):
                    # This is a header
                    if current_segment:
                        result.append(current_segment.strip())
                    current_segment = segment + "\n"
                else:
                    current_segment += segment

        if current_segment:
            result.append(current_segment.strip())

        return result if result else [text]

    def chunk_text(self, text: str, metadata: Dict[str, Any]) -> List[Dict[str, Any]]:
        """Chunk text into segments with metadata.

        Args:
            text: Text to chunk
            metadata: Document metadata (chapter_name, section_title, page_url)

        Returns:
            List of chunks with metadata
        """
        chunks = []

        # First split by markdown structure
        segments = self.split_by_markdown_structure(text)

        for segment in segments:
            # Check if segment needs further splitting
            token_count = self.count_tokens(segment)

            if token_count <= self.chunk_size:
                # Segment fits in one chunk
                chunks.append({
                    "content": segment,
                    "token_count": token_count,
                    **metadata
                })
            else:
                # Split segment into smaller chunks
                words = segment.split()
                current_chunk = []
                current_tokens = 0

                for word in words:
                    word_tokens = self.count_tokens(word)

                    if current_tokens + word_tokens > self.chunk_size:
                        # Save current chunk
                        chunk_text = " ".join(current_chunk)
                        chunks.append({
                            "content": chunk_text,
                            "token_count": self.count_tokens(chunk_text),
                            **metadata
                        })

                        # Start new chunk with overlap
                        overlap_words = current_chunk[-self.chunk_overlap:] if len(current_chunk) > self.chunk_overlap else current_chunk
                        current_chunk = overlap_words + [word]
                        current_tokens = self.count_tokens(" ".join(current_chunk))
                    else:
                        current_chunk.append(word)
                        current_tokens += word_tokens

                # Add remaining chunk
                if current_chunk:
                    chunk_text = " ".join(current_chunk)
                    chunks.append({
                        "content": chunk_text,
                        "token_count": self.count_tokens(chunk_text),
                        **metadata
                    })

        return chunks

    def process_documents(self, documents: List[Dict[str, Any]]) -> List[Dict[str, Any]]:
        """Process multiple documents and chunk them.

        Args:
            documents: List of documents to chunk

        Returns:
            List of all chunks from all documents
        """
        all_chunks = []

        for doc in documents:
            metadata = {
                "chapter_name": doc["chapter_name"],
                "section_title": doc["section_title"],
                "page_url": doc["page_url"]
            }

            chunks = self.chunk_text(doc["content"], metadata)
            all_chunks.extend(chunks)

            logger.info(
                f"Chunked '{doc['chapter_name']}' into {len(chunks)} chunks "
                f"(avg {sum(c['token_count'] for c in chunks) // len(chunks)} tokens/chunk)"
            )

        return all_chunks

    def save_chunks(self, chunks: List[Dict[str, Any]], output_file: str) -> None:
        """Save chunks to JSON file.

        Args:
            chunks: List of chunks to save
            output_file: Path to output file
        """
        output_path = Path(output_file)
        output_path.parent.mkdir(parents=True, exist_ok=True)

        with open(output_path, "w", encoding="utf-8") as f:
            json.dump(chunks, f, indent=2, ensure_ascii=False)

        logger.info(f"Saved {len(chunks)} chunks to {output_file}")


def main():
    """Main entry point for text chunking."""
    # Load documents
    input_file = "./data/processed/documents.json"
    output_file = "./data/processed/chunks.json"

    logger.info(f"Loading documents from {input_file}")
    with open(input_file, "r", encoding="utf-8") as f:
        documents = json.load(f)

    # Chunk documents
    chunker = TextChunker(chunk_size=512, chunk_overlap=50)
    chunks = chunker.process_documents(documents)

    # Save chunks
    chunker.save_chunks(chunks, output_file)

    logger.info(f"Chunking complete. Created {len(chunks)} chunks from {len(documents)} documents.")


if __name__ == "__main__":
    main()
