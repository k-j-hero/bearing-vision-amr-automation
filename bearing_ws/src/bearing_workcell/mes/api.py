"""Read-only HTTP API for the workcell MES."""

from pathlib import Path
from time import perf_counter
from typing import Annotated, Literal

import psycopg
from fastapi import FastAPI, HTTPException, Query
from fastapi.responses import FileResponse, JSONResponse
from pydantic import BaseModel, ConfigDict, Field, StringConstraints

from . import store
from .agent import answer
from .importer import SOURCE_PATTERN


app = FastAPI(title="베어링 공정 MES", version="1.0")
Source = Annotated[str, StringConstraints(pattern=SOURCE_PATTERN, min_length=1, max_length=80)]
Token = Annotated[str, StringConstraints(
    strip_whitespace=True, min_length=1, max_length=256, pattern=r"^[^\x00-\x1f\x7f]+$",
)]
Mode = Literal["sim", "real"]


class Question(BaseModel):
    model_config = ConfigDict(extra="forbid", str_strip_whitespace=True)
    source: Source
    mode: Mode = "sim"
    exp_tag: Token | None = None
    run_id: Token | None = None
    question: str = Field(min_length=1, max_length=1500)


@app.exception_handler(store.SourceMissing)
async def missing_source(request, exc):
    return JSONResponse(status_code=404, content={"detail": "해당 로그 소스를 찾을 수 없습니다."})


@app.exception_handler(psycopg.OperationalError)
@app.exception_handler(psycopg.errors.UndefinedTable)
@app.exception_handler(store.DatabaseNotConfigured)
async def database_unavailable(request, exc):
    return JSONResponse(
        status_code=503, content={"detail": "MES PostgreSQL 연결과 최초 로그 가져오기를 확인하세요."},
    )


@app.get("/", include_in_schema=False)
def dashboard():
    return FileResponse(Path(__file__).with_name("dashboard.html"))


@app.get("/health")
def health():
    with store.connect() as conn:
        conn.execute("SELECT 1")
    return {"status": "ok"}


@app.get("/api/sources")
def list_sources():
    return {"sources": store.source_list()}


@app.get("/api/overview")
def overview(
    source: Annotated[str, Query(pattern=SOURCE_PATTERN, max_length=80)],
    mode: Mode = "sim", exp_tag: Token | None = None, run_id: Token | None = None,
):
    return store.overview({"source": source, "mode": mode, "exp_tag": exp_tag, "run_id": run_id})


@app.post("/api/ask")
def ask(request: Question):
    started = perf_counter()
    db_revision_ms = 0.0
    db_query_ms = 0.0
    scope = request.model_dump(exclude={"question"})
    # A hot cache only needs a cheap revision check. A miss loads one coherent snapshot.
    for _ in range(2):
        before = perf_counter()
        revision = store.get_revision(request.source)
        db_revision_ms += (perf_counter() - before) * 1000

        def load_facts():
            nonlocal db_query_ms
            query_started = perf_counter()
            try:
                return store.overview(scope, expected_revision=revision)
            finally:
                db_query_ms += (perf_counter() - query_started) * 1000

        try:
            result = answer(request.question, scope=scope, version=revision, load_facts=load_facts)
        except store.RevisionChanged:
            continue
        timings = {
            **result.get("timings_ms", {}),
            "db_revision": round(db_revision_ms, 2), "db_query": round(db_query_ms, 2),
            "server_total": round((perf_counter() - started) * 1000, 2),
        }
        return {**result, "scope": scope, "revision": revision, "timings_ms": timings}
    raise HTTPException(409, "가져온 데이터가 변경되었습니다. 다시 조회하세요.")
