from pymongo import UpdateOne


async def insert_events(collection, documents: dict[str, dict]) -> int:
    """이벤트 ID로 저장해 일부만 성공한 배치를 재시도해도 중복을 피한다."""
    result = await collection.bulk_write(
        [
            UpdateOne({"_id": event_id}, {"$setOnInsert": document}, upsert=True)
            for event_id, document in documents.items()
        ],
        ordered=False,
    )
    return result.upserted_count
