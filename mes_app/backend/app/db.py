"""Async PostgreSQL connection pool and read-only session management."""

from __future__ import annotations

from contextlib import asynccontextmanager
from typing import AsyncIterator

from sqlalchemy import text
from sqlalchemy.ext.asyncio import AsyncEngine, AsyncSession, async_sessionmaker, create_async_engine

from .schema import SCHEMA_STATEMENTS


class Database:
    """Manages async SQLAlchemy engine, DDL bootstrap, and read-only agent transactions."""

    def __init__(self, database_url: str) -> None:
        self.engine: AsyncEngine = create_async_engine(
            database_url,
            pool_pre_ping=True,
            pool_size=5,
            max_overflow=10,
        )
        self._session_factory = async_sessionmaker(self.engine, expire_on_commit=False)

    async def init_schema(self) -> None:
        async with self.engine.begin() as conn:
            for ddl in SCHEMA_STATEMENTS:
                await conn.execute(text(ddl))

    async def ping(self) -> bool:
        try:
            async with self.engine.connect() as conn:
                await conn.execute(text("SELECT 1"))
            return True
        except Exception:
            return False

    @asynccontextmanager
    async def session(self) -> AsyncIterator[AsyncSession]:
        async with self._session_factory() as sess:
            try:
                yield sess
                await sess.commit()
            except Exception:
                await sess.rollback()
                raise

    @asynccontextmanager
    async def read_only_session(self) -> AsyncIterator[AsyncSession]:
        """Dedicated read-only transaction for AI Agent Tool-Calling (never writes)."""
        async with self._session_factory() as sess:
            await sess.execute(text("SET TRANSACTION READ ONLY"))
            try:
                yield sess
            finally:
                await sess.rollback()

    async def dispose(self) -> None:
        await self.engine.dispose()
