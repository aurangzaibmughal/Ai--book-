"""Embedding generation script for document chunks.

This script generates embeddings for text chunks using OpenAI's API
and stores them in Qdrant vector database.
"""

import json
import asyncio
from pathlib import Path
from typing import List, Dict, Any
import logging
from uuid import uuid4

from src.services.openai_service import OpenAIService
from src.services.qdrant_service import QdrantService
from src.models.document import DocumentChunk

logging.basicConfig(level=logging.INFO)
logger = logging.getLogger(__name__)


class EmbeddingGenerator:
    """Generates embeddings for document chunks and stores them in Qdrant.

    Attributes:
        openai_service: OpenAI service for generating embeddings
        qdrant_service: Qdrant service for storing embeddings
        batch_size: Number of chunks to process in each batch
    """

    def __init__(self, batch_size: int = 10):
        """Initialize embedding generator.

        Args:
            batch_size: Number of chunks to process in each batch
        """
        self.openai_service = OpenAIService()
        self.qdrant_service = QdrantService()
        self.batch_size = batch_size

    async def generate_embedding_for_chunk(self, chunk: Dict[str, Any]) -> DocumentChunk:
        """Generate embedding for a single chunk.

        Args:
            chunk: Chunk data with content and metadata

        Returns:
            DocumentChunk with embedding

        Raises:
            Exception: If embedding generation fails
        """
        try:
            # Generate embedding
            embedding = await self.openai_service.generate_embedding(chunk["content"])

            # Create DocumentChunk object
            document_chunk = DocumentChunk(
                chunk_id=str(uuid4()),
                content=chunk["content"],
                chapter_name=chunk["chapter_name"],
                section_title=chunk["section_title"],
                page_url=chunk["page_url"],
                embedding=embedding,
                token_count=chunk["token_count"]
            )

            return document_chunk

        except Exception as e:
            logger.error(f"Failed to generate embedding for chunk: {str(e)}")
            raise

    async def process_batch(self, chunks: List[Dict[str, Any]]) -> List[DocumentChunk]:
        """Process a batch of chunks and generate embeddings.

        Args:
            chunks: List of chunks to process

        Returns:
            List of DocumentChunk objects with embeddings
        """
        tasks = [self.generate_embedding_for_chunk(chunk) for chunk in chunks]
        results = await asyncio.gather(*tasks, return_exceptions=True)

        # Filter out failed chunks
        successful_chunks = []
        for i, result in enumerate(results):
            if isinstance(result, Exception):
                logger.error(f"Failed to process chunk {i}: {str(result)}")
            else:
                successful_chunks.append(result)

        return successful_chunks

    async def process_all_chunks(self, chunks: List[Dict[str, Any]]) -> List[DocumentChunk]:
        """Process all chunks in batches.

        Args:
            chunks: List of all chunks to process

        Returns:
            List of all DocumentChunk objects with embeddings
        """
        all_document_chunks = []
        total_batches = (len(chunks) + self.batch_size - 1) // self.batch_size

        logger.info(f"Processing {len(chunks)} chunks in {total_batches} batches...")

        for i in range(0, len(chunks), self.batch_size):
            batch = chunks[i:i + self.batch_size]
            batch_num = i // self.batch_size + 1

            logger.info(f"Processing batch {batch_num}/{total_batches} ({len(batch)} chunks)...")

            try:
                document_chunks = await self.process_batch(batch)
                all_document_chunks.extend(document_chunks)

                logger.info(
                    f"Batch {batch_num} complete. "
                    f"Generated {len(document_chunks)} embeddings. "
                    f"Total: {len(all_document_chunks)}/{len(chunks)}"
                )

                # Add delay to avoid rate limiting
                if i + self.batch_size < len(chunks):
                    await asyncio.sleep(1)

            except Exception as e:
                logger.error(f"Failed to process batch {batch_num}: {str(e)}")
                continue

        return all_document_chunks

    async def store_embeddings(self, document_chunks: List[DocumentChunk]) -> bool:
        """Store document chunks with embeddings in Qdrant.

        Args:
            document_chunks: List of DocumentChunk objects with embeddings

        Returns:
            True if storage successful
        """
        try:
            # Ensure collection exists
            await self.qdrant_service.create_collection()

            # Store chunks in batches
            batch_size = 100
            total_batches = (len(document_chunks) + batch_size - 1) // batch_size

            logger.info(f"Storing {len(document_chunks)} chunks in {total_batches} batches...")

            for i in range(0, len(document_chunks), batch_size):
                batch = document_chunks[i:i + batch_size]
                batch_num = i // batch_size + 1

                logger.info(f"Storing batch {batch_num}/{total_batches} ({len(batch)} chunks)...")

                await self.qdrant_service.store_chunks(batch)

                logger.info(f"Batch {batch_num} stored successfully.")

            logger.info(f"All {len(document_chunks)} chunks stored in Qdrant.")
            return True

        except Exception as e:
            logger.error(f"Failed to store embeddings: {str(e)}")
            return False

    async def run(self, input_file: str) -> bool:
        """Run the embedding generation pipeline.

        Args:
            input_file: Path to chunks JSON file

        Returns:
            True if successful
        """
        logger.info("Starting embedding generation...")

        # Load chunks
        logger.info(f"Loading chunks from {input_file}")
        with open(input_file, "r", encoding="utf-8") as f:
            chunks = json.load(f)

        logger.info(f"Loaded {len(chunks)} chunks")

        # Generate embeddings
        document_chunks = await self.process_all_chunks(chunks)

        if not document_chunks:
            logger.error("No embeddings generated. Aborting.")
            return False

        logger.info(f"Successfully generated {len(document_chunks)} embeddings")

        # Store in Qdrant
        success = await self.store_embeddings(document_chunks)

        if success:
            logger.info("Embedding generation complete!")
        else:
            logger.error("Failed to store embeddings in Qdrant")

        return success


async def main():
    """Main entry point for embedding generation."""
    input_file = "./data/processed/chunks.json"

    generator = EmbeddingGenerator(batch_size=10)
    success = await generator.run(input_file)

    if success:
        print("✓ Embedding generation complete!")
    else:
        print("✗ Embedding generation failed!")


if __name__ == "__main__":
    asyncio.run(main())
