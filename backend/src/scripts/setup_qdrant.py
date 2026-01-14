"""Script to setup Qdrant Cloud collection for textbook chunks.

This script creates the Qdrant collection with the appropriate configuration
for storing document embeddings.
"""

import asyncio
from qdrant_client import QdrantClient
from qdrant_client.models import Distance, VectorParams
import sys
import os

# Add parent directory to path
sys.path.insert(0, os.path.dirname(os.path.dirname(__file__)))

from src.core.config import settings


async def setup_qdrant_collection() -> None:
    """Create Qdrant collection for textbook chunks.

    This function creates a collection with:
    - Vector size: 1536 (text-embedding-ada-002)
    - Distance metric: Cosine similarity
    - HNSW index for fast approximate nearest neighbor search
    """
    try:
        # Initialize Qdrant client
        client = QdrantClient(
            url=settings.qdrant_url,
            api_key=settings.qdrant_api_key
        )

        # Check if collection already exists
        collections = client.get_collections().collections
        collection_names = [col.name for col in collections]

        if settings.qdrant_collection_name in collection_names:
            print(f"Collection '{settings.qdrant_collection_name}' already exists.")
            print("Skipping creation.")
            return

        # Create collection
        client.create_collection(
            collection_name=settings.qdrant_collection_name,
            vectors_config=VectorParams(
                size=settings.qdrant_vector_size,
                distance=Distance.COSINE
            )
        )

        print(f"✓ Created collection '{settings.qdrant_collection_name}'")
        print(f"  - Vector size: {settings.qdrant_vector_size}")
        print(f"  - Distance metric: Cosine similarity")
        print(f"  - Index: HNSW (default)")

    except Exception as e:
        print(f"✗ Error creating Qdrant collection: {str(e)}")
        sys.exit(1)


if __name__ == "__main__":
    print("Setting up Qdrant Cloud collection...")
    asyncio.run(setup_qdrant_collection())
    print("Setup complete!")
