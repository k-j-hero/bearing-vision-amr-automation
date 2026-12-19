"""Read-Only Monitoring & Diagnostic AI Agent (API-13~15, TOOL-01~04) with Rule-based fallback."""

from __future__ import annotations

import asyncio
import json
import time
from collections import deque
from typing import Any, Deque, Dict, List, Optional, Tuple

import httpx
from openai import AsyncOpenAI

from .analytics import (
    cell_health_brief,
    compare_metrics,
    compute_loss_pareto,
    extract_time_capsule,
    query_events,
    query_living_kb,
    runs_summary,
)
from .config import Settings
from .db import Database

RECOVERY_SOP: Dict[str, Dict[str, Any]] = {
    "NONE": {
        "owner": "공통",
        "cause": "정상 상태(오류 없음)",
        "steps": [
            "현재 활성 작업 지시 및 슬롯 상태를 모니터링하세요.",
            "비정상 대기 시 /api/status/current 로 OT 연결 상태를 확인하세요.",
            "필요 시 작업자 명령으로 일시정지/재개할 수 있습니다.",
        ],
        "config_keys": ["system.mode"],
    },
    "VIS_GLARE_FAIL": {
        "owner": "파트 A (비전/조명)",
        "cause": "상단 D435i 영상의 조명 난반사(포화 픽셀 비율 초과) 또는 초점/판별 불확실",
        "steps": [
            "상단 조명 디퓨저 위치 및 반사광 차단 상태를 점검하세요.",
            "작업대 위 베어링 표면 이물질/반사 각도를 확인한 뒤 재촬영 위치로 정리하세요.",
            "현장 안전 확인 후 작업자 명령(CONFIRM_RECOVERY)으로 IDLE 복귀하세요.",
        ],
        "config_keys": ["vision.glare_threshold", "timeouts_ms.inspect_service"],
    },
    "JIG_GRASP_FAIL": {
        "owner": "파트 A (SO-101) / 파트 B (Dobot)",
        "cause": "그리퍼 파지 실패, 포켓 안착 오차 초과 또는 NG 배출판 적재 한계",
        "steps": [
            "SO-101 그리퍼와 6구 트레이 포켓 정렬(또는 Dobot 진공 흡착컵/압력)을 점검하세요.",
            "잘못 놓인 베어링이나 NG 구역 잔류 부품을 수동 정리하세요.",
            "안전 확인 후 CONFIRM_RECOVERY 로 복구하세요.",
        ],
        "config_keys": ["safety_limits.so101_max_vel_scale", "safety_limits.dobot_max_vel_scale"],
    },
    "CAL_MARKER_MISS": {
        "owner": "파트 A (비전 캘리브레이션)",
        "cause": "상단 카메라 시야 내 작업대 고정 ArUco 기준 마커 가림 또는 미검출",
        "steps": [
            "로봇 팔이나 케이블이 작업대 고정 기준 마커를 가리지 않았는지 확인하세요.",
            "카메라 마운트 고정 상태와 조명을 점검하세요.",
            "시야 확보 후 CONFIRM_RECOVERY 로 복구하세요.",
        ],
        "config_keys": ["workspace_offsets_m.camera_d435i", "vision.image_width"],
    },
    "DOCK_TOL_EXCEED": {
        "owner": "파트 B (TB3 정밀 도킹)",
        "cause": "Waffle Pi 4단계 정밀 도킹 위치/각도 오차가 허용치 초과 또는 마커 유실",
        "steps": [
            "작업대 측면 도킹 마커 가림 여부와 TB3 전면 카메라/정렬 가이드 간섭을 확인하세요.",
            "TB3 초기 진입 각도가 과도하면 수동으로 사전 도킹 지점 근처로 재배치하세요.",
            "점검 후 CONFIRM_RECOVERY 로 복귀해 도킹을 재시도하세요.",
        ],
        "config_keys": ["docking.dock_pos_tol_mm", "docking.dock_yaw_tol_deg", "docking.dock_max_retries"],
    },
    "COM_TIMEOUT": {
        "owner": "파트 A/B 통신 또는 전역 비상정지",
        "cause": "ROS 2 서비스/액션 응답 초과, Modbus TCP(:5020) 단절 또는 E-Stop 발동",
        "steps": [
            "전원·이더넷/USB 연결 및 ROS 2 노드(작업셀/컨베이어/도봇/TB3) 생존 여부를 점검하세요.",
            "비상정지(estop_latched) 상태라면 현장 안전 확인 후 CLEAR_ESTOP 을 먼저 실행하세요.",
            "이어서 CONFIRM_RECOVERY 로 IDLE 상태로 복귀하세요.",
        ],
        "config_keys": ["timeouts_ms.inspect_service", "timeouts_ms.pick_place_action", "timeouts_ms.conveyor_step"],
    },
}

_OPENAI_TOOLS: List[Dict[str, Any]] = [
    {
        "type": "function",
        "function": {
            "name": "get_recent_events",
            "description": "Read recent events timeline from PostgreSQL (read-only).",
            "parameters": {
                "type": "object",
                "properties": {
                    "run_id": {"type": ["string", "null"]},
                    "state": {"type": ["string", "null"]},
                    "limit": {"type": "integer", "minimum": 1, "maximum": 50},
                    "fail_code_only": {"type": "boolean"},
                },
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "query_metrics_compare",
            "description": "Compare KPI metrics between baseline and target exp_tag/jig_ver.",
            "parameters": {
                "type": "object",
                "properties": {
                    "baseline_exp_tag": {"type": "string"},
                    "target_exp_tag": {"type": ["string", "null"]},
                    "baseline_jig_ver": {"type": ["string", "null"]},
                    "target_jig_ver": {"type": ["string", "null"]},
                },
                "required": ["baseline_exp_tag"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "get_recovery_sop",
            "description": "Lookup deterministic operator recovery SOP for a fail_code.",
            "parameters": {
                "type": "object",
                "properties": {
                    "fail_code": {
                        "type": "string",
                        "enum": list(RECOVERY_SOP.keys()),
                    }
                },
                "required": ["fail_code"],
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "query_runs_summary",
            "description": "List available experiments and top runs sorted by error/time.",
            "parameters": {
                "type": "object",
                "properties": {
                    "run_id": {"type": ["string", "null"]},
                    "exp_tag": {"type": ["string", "null"]},
                    "jig_ver": {"type": ["string", "null"]},
                    "record_type": {"type": ["string", "null"]},
                    "fail_code": {"type": ["string", "null"]},
                    "verdict": {"type": ["string", "null"]},
                    "sort_by": {
                        "type": "string",
                        "enum": ["recorded_at_desc", "dock_pos_err_desc", "place_err_desc", "total_ms_desc"],
                    },
                    "limit": {"type": "integer", "minimum": 1, "maximum": 20},
                },
            },
        },
    },
    {
        "type": "function",
        "function": {
            "name": "get_cell_health_brief",
            "description": "Compute read-only line health, 2-slot handover wait bottleneck, docking drift trend, and fault totals.",
            "parameters": {
                "type": "object",
                "properties": {
                    "exp_tag": {"type": ["string", "null"]},
                    "recent_batches": {"type": "integer", "minimum": 2, "maximum": 30},
                },
            },
        },
    },
]


def _schema_to_gemini(node: Dict[str, Any]) -> Dict[str, Any]:
    """Convert JSON-Schema tool definition to Gemini v1beta Schema (single type + nullable)."""
    out: Dict[str, Any] = {}
    t = node.get("type")
    if isinstance(t, list):
        non_null = [x for x in t if x != "null"]
        out["type"] = non_null[0] if non_null else "string"
        if "null" in t:
            out["nullable"] = True
    elif isinstance(t, str):
        out["type"] = t
    for key in ("description", "enum", "minimum", "maximum", "required"):
        if key in node:
            out[key] = node[key]
    if "properties" in node and isinstance(node["properties"], dict):
        out["properties"] = {k: _schema_to_gemini(v) for k, v in node["properties"].items()}
    return out


def _gemini_function_declarations() -> List[Dict[str, Any]]:
    decls: List[Dict[str, Any]] = []
    for item in _OPENAI_TOOLS:
        fn = item["function"]
        decls.append(
            {
                "name": fn["name"],
                "description": fn["description"],
                "parameters": _schema_to_gemini(fn.get("parameters", {"type": "object", "properties": {}})),
            }
        )
    return decls


_GEMINI_TOOLS_CACHE = [{"functionDeclarations": _gemini_function_declarations()}]


class RateLimitExceeded(Exception):
    pass


class MonitoringAgent:
    """Read-Only AI Agent with strict 5s wall-clock cap, 10s diagnosis cache, and Rule-based fallback."""

    def __init__(
        self,
        db: Database,
        settings: Settings,
        gemini_transport: Optional[httpx.AsyncBaseTransport] = None,
    ) -> None:
        self._db = db
        self._settings = settings
        self._gemini_transport = gemini_transport
        self._call_times: Deque[float] = deque()
        self._diag_cache: Dict[Tuple[Optional[str], str], Tuple[float, Dict[str, Any]]] = {}

    def _check_rate_limit(self) -> None:
        now = time.monotonic()
        while self._call_times and (now - self._call_times[0]) > 60.0:
            self._call_times.popleft()
        if len(self._call_times) >= self._settings.agent_rate_limit_per_min:
            raise RateLimitExceeded("AI agent rate limit exceeded (max 20 req/min)")
        self._call_times.append(now)

    async def _run_tool(self, name: str, args: Dict[str, Any]) -> Dict[str, Any]:
        if name == "get_recovery_sop":
            fc = str(args.get("fail_code", "NONE"))
            return RECOVERY_SOP.get(fc, RECOVERY_SOP["COM_TIMEOUT"])

        async with self._db.read_only_session() as sess:
            if name == "get_recent_events":
                rows = await query_events(
                    sess,
                    run_id=args.get("run_id"),
                    state=args.get("state"),
                    fail_code_only=bool(args.get("fail_code_only", False)),
                    limit=int(args.get("limit", 15)),
                )
                return {"events": rows}
            if name == "query_metrics_compare":
                return await compare_metrics(
                    sess,
                    baseline_exp_tag=str(args["baseline_exp_tag"]),
                    baseline_jig_ver=args.get("baseline_jig_ver"),
                    target_exp_tag=args.get("target_exp_tag"),
                    target_jig_ver=args.get("target_jig_ver"),
                )
            if name == "query_runs_summary":
                return await runs_summary(
                    sess,
                    run_id=args.get("run_id"),
                    exp_tag=args.get("exp_tag"),
                    jig_ver=args.get("jig_ver"),
                    record_type=args.get("record_type"),
                    fail_code=args.get("fail_code"),
                    verdict=args.get("verdict"),
                    sort_by=str(args.get("sort_by", "recorded_at_desc")),
                    limit=int(args.get("limit", 10)),
                )
            if name == "get_cell_health_brief":
                return await cell_health_brief(
                    sess,
                    exp_tag=args.get("exp_tag"),
                    recent_batches=int(args.get("recent_batches", 12)),
                )
        raise ValueError(f"Unknown read-only tool: {name}")

    async def _call_gms_single_shot(
        self,
        model: str,
        system_prompt: str,
        user_prompt: str,
        facts: Dict[str, Any],
        json_mode: bool = True,
    ) -> Tuple[Optional[str], Dict[str, int]]:
        """Invoke SSAFY GMS with zero tool-calling round-trips for structured Single-Shot endpoints."""
        if not self._settings.gms_api_key:
            return None, {"prompt": 0, "completion": 0}
        timeout_s = self._settings.agent_timeout_ms / 1000.0
        facts_json = json.dumps(facts, ensure_ascii=False)
        usage = {"prompt": 0, "completion": 0}

        if model.startswith("gemini-"):
            base = self._settings.gms_gemini_base_url.rstrip("/")
            url = f"{base}/models/{model}:generateContent"
            headers = {"Content-Type": "application/json", "x-goog-api-key": self._settings.gms_api_key}
            gen_cfg: Dict[str, Any] = {"temperature": 0.1}
            if json_mode:
                gen_cfg["responseMimeType"] = "application/json"
            payload = {
                "systemInstruction": {"parts": [{"text": system_prompt}]},
                "contents": [{"role": "user", "parts": [{"text": f"{user_prompt}\n\n[DB/OT Ground-Truth JSON]\n{facts_json}"}]}],
                "generationConfig": gen_cfg,
            }
            async with httpx.AsyncClient(timeout=timeout_s, transport=self._gemini_transport) as client:
                try:
                    resp = await asyncio.wait_for(client.post(url, headers=headers, json=payload), timeout=timeout_s)
                    resp.raise_for_status()
                    body = resp.json()
                    umeta = body.get("usageMetadata") or {}
                    usage["prompt"] = int(umeta.get("promptTokenCount") or 0)
                    usage["completion"] = int(umeta.get("candidatesTokenCount") or 0)
                    parts = ((body.get("candidates") or [{}])[0].get("content") or {}).get("parts") or []
                    texts = [str(p.get("text", "")) for p in parts if isinstance(p, dict) and "text" in p and not p.get("thought")]
                    return ("\n".join(t for t in texts if t.strip()).strip() or None), usage
                except Exception:
                    return None, usage

        client = AsyncOpenAI(
            api_key=self._settings.gms_api_key,
            base_url=self._settings.gms_base_url,
            timeout=timeout_s,
        )
        try:
            kwargs: Dict[str, Any] = {
                "model": model,
                "messages": [
                    {"role": "system", "content": system_prompt},
                    {"role": "user", "content": f"{user_prompt}\n\n[DB/OT Ground-Truth JSON]\n{facts_json}"},
                ],
            }
            if not model.startswith(("gpt-5", "o1", "o3", "o4")):
                kwargs["temperature"] = 0.1
            if json_mode:
                kwargs["response_format"] = {"type": "json_object"}
            resp = await asyncio.wait_for(client.chat.completions.create(**kwargs), timeout=timeout_s)
            if resp.usage:
                usage["prompt"] = int(resp.usage.prompt_tokens or 0)
                usage["completion"] = int(resp.usage.completion_tokens or 0)
            return (resp.choices[0].message.content or "").strip() or None, usage
        except Exception:
            return None, usage
        finally:
            await client.close()

    @staticmethod
    def _parse_json_obj(raw: Optional[str]) -> Optional[Dict[str, Any]]:
        if not raw:
            return None
        cleaned = raw.strip()
        if cleaned.startswith("```"):
            cleaned = cleaned.strip("`").lstrip("json").strip()
        try:
            obj = json.loads(cleaned)
            return obj if isinstance(obj, dict) else None
        except Exception:
            return None

    async def _call_gms(
        self, model: str, system_prompt: str, user_prompt: str, preloaded: List[Tuple[str, Dict[str, Any]]]
    ) -> Tuple[Optional[str], List[str], Dict[str, int]]:
        """Invoke SSAFY GMS proxy (OpenAI Bearer or Gemini x-goog-api-key) within timeout."""
        if not self._settings.gms_api_key:
            return None, [t for t, _ in preloaded], {"prompt": 0, "completion": 0}
        if model.startswith("gemini-"):
            return await self._call_gms_gemini(model, system_prompt, user_prompt, preloaded)
        return await self._call_gms_openai(model, system_prompt, user_prompt, preloaded)

    async def _call_gms_openai(
        self, model: str, system_prompt: str, user_prompt: str, preloaded: List[Tuple[str, Dict[str, Any]]]
    ) -> Tuple[Optional[str], List[str], Dict[str, int]]:
        client = AsyncOpenAI(
            api_key=self._settings.gms_api_key,
            base_url=self._settings.gms_base_url,
            timeout=self._settings.agent_timeout_ms / 1000.0,
        )
        messages: List[Dict[str, Any]] = [
            {"role": "system", "content": system_prompt},
            {"role": "user", "content": user_prompt},
            {
                "role": "system",
                "content": f"Preloaded read-only DB facts: {json.dumps([{'tool': k, 'data': v} for k, v in preloaded], ensure_ascii=False)}",
            },
        ]
        tools_used = [t for t, _ in preloaded]
        usage = {"prompt": 0, "completion": 0}

        async def _loop() -> Optional[str]:
            for _ in range(3):
                kwargs: Dict[str, Any] = {
                    "model": model,
                    "messages": messages,
                    "tools": _OPENAI_TOOLS,
                }
                if not model.startswith(("gpt-5", "o1", "o3", "o4")):
                    kwargs["temperature"] = 0.1
                resp = await client.chat.completions.create(**kwargs)
                if resp.usage:
                    usage["prompt"] += int(resp.usage.prompt_tokens or 0)
                    usage["completion"] += int(resp.usage.completion_tokens or 0)
                msg = resp.choices[0].message
                if not msg.tool_calls:
                    return msg.content
                messages.append(msg.model_dump())
                for tc in msg.tool_calls:
                    tname = tc.function.name
                    targs = json.loads(tc.function.arguments or "{}")
                    tools_used.append(tname)
                    try:
                        out = await self._run_tool(tname, targs)
                    except Exception as exc:
                        out = {"error": str(exc)}
                    messages.append(
                        {"role": "tool", "tool_call_id": tc.id, "content": json.dumps(out, ensure_ascii=False)}
                    )
            return None

        try:
            text_out = await asyncio.wait_for(_loop(), timeout=self._settings.agent_timeout_ms / 1000.0)
            return text_out, list(dict.fromkeys(tools_used)), usage
        except Exception:
            return None, list(dict.fromkeys(tools_used)), usage
        finally:
            await client.close()

    async def _call_gms_gemini(
        self, model: str, system_prompt: str, user_prompt: str, preloaded: List[Tuple[str, Dict[str, Any]]]
    ) -> Tuple[Optional[str], List[str], Dict[str, int]]:
        base = self._settings.gms_gemini_base_url.rstrip("/")
        url = f"{base}/models/{model}:generateContent"
        headers = {
            "Content-Type": "application/json",
            "x-goog-api-key": self._settings.gms_api_key,
        }
        preloaded_text = json.dumps([{"tool": k, "data": v} for k, v in preloaded], ensure_ascii=False)
        contents: List[Dict[str, Any]] = [
            {
                "role": "user",
                "parts": [{"text": f"{user_prompt}\n\n[Preloaded read-only DB facts]\n{preloaded_text}"}],
            }
        ]
        tools_used = [t for t, _ in preloaded]
        usage = {"prompt": 0, "completion": 0}
        timeout_s = self._settings.agent_timeout_ms / 1000.0

        async def _loop(client: httpx.AsyncClient) -> Optional[str]:
            for _ in range(3):
                payload = {
                    "systemInstruction": {"parts": [{"text": system_prompt}]},
                    "contents": contents,
                    "tools": _GEMINI_TOOLS_CACHE,
                    "generationConfig": {"temperature": 0.1},
                }
                resp = await client.post(url, headers=headers, json=payload)
                resp.raise_for_status()
                body = resp.json()
                umeta = body.get("usageMetadata") or {}
                usage["prompt"] += int(umeta.get("promptTokenCount") or 0)
                usage["completion"] += int(umeta.get("candidatesTokenCount") or 0)
                cands = body.get("candidates") or []
                if not cands:
                    return None
                content = cands[0].get("content") or {}
                parts = content.get("parts") or []
                fn_calls = [p["functionCall"] for p in parts if isinstance(p, dict) and "functionCall" in p]
                if not fn_calls:
                    texts = [
                        str(p.get("text", ""))
                        for p in parts
                        if isinstance(p, dict) and "text" in p and not p.get("thought")
                    ]
                    joined = "\n".join(t for t in texts if t.strip()).strip()
                    return joined or None

                contents.append({"role": "model", "parts": parts})
                fn_responses = []
                for fc in fn_calls:
                    tname = str(fc.get("name", ""))
                    targs = fc.get("args") or {}
                    tools_used.append(tname)
                    try:
                        out = await self._run_tool(tname, targs)
                    except Exception as exc:
                        out = {"error": str(exc)}
                    fn_responses.append({"functionResponse": {"name": tname, "response": out}})
                contents.append({"role": "user", "parts": fn_responses})
            return None

        async with httpx.AsyncClient(timeout=timeout_s, transport=self._gemini_transport) as client:
            try:
                text_out = await asyncio.wait_for(_loop(client), timeout=timeout_s)
                return text_out, list(dict.fromkeys(tools_used)), usage
            except Exception:
                return None, list(dict.fromkeys(tools_used)), usage

    async def diagnose(
        self,
        run_id: Optional[str],
        fail_code: str,
        window_events: int = 15,
        live_snapshot: Optional[Dict[str, Any]] = None,
        ring_snapshots: Optional[List[Dict[str, Any]]] = None,
    ) -> Dict[str, Any]:
        self._check_rate_limit()
        interrupted = (live_snapshot or {}).get("interrupted_slots") or []
        slot_sig = tuple((str(s.get("slot")), str(s.get("fsm"))) for s in interrupted)
        cache_key = (run_id, fail_code, slot_sig, bool((live_snapshot or {}).get("estop_latched")))
        now = time.monotonic()
        cached = self._diag_cache.get(cache_key)
        if cached and (now - cached[0]) <= 10.0:
            return cached[1]

        started = time.monotonic()
        sop = RECOVERY_SOP.get(fail_code, RECOVERY_SOP["COM_TIMEOUT"])
        rings = ring_snapshots if ring_snapshots is not None else ([live_snapshot] if live_snapshot else [])
        try:
            async with self._db.read_only_session() as sess:
                time_capsule = await extract_time_capsule(sess, run_id=run_id, ring_snapshots=rings, limit=min(window_events, 12))
                living_kb = await query_living_kb(sess, fail_code=fail_code, limit=3)
        except Exception:
            time_capsule = {
                "steps": [
                    {
                        "ts": str(s.get("timestamp", ""))[11:19],
                        "source": "live_ring",
                        "state": f"CELL={s.get('cell_state')} / AMR={s.get('amr_state')}",
                        "event": f"CORRIDOR={s.get('corridor_locked_by') or 'FREE'}",
                        "fail_code": s.get("last_fail_code"),
                        "meta": {"interrupted_slots": s.get("interrupted_slots") or []},
                    }
                    for s in rings[-10:]
                ],
                "corridor_locked_by": (live_snapshot or {}).get("corridor_locked_by"),
                "interrupted_slots": interrupted,
            }
            living_kb = {"fail_code": fail_code, "past_cases": [], "sop_revision_requests": 0}

        recurring_count = sum(
            1 for s in time_capsule.get("steps", []) if s.get("fail_code") == fail_code and fail_code != "NONE"
        )
        ot_context = {
            "cell_state": (live_snapshot or {}).get("cell_state"),
            "amr_state": (live_snapshot or {}).get("amr_state"),
            "estop_latched": (live_snapshot or {}).get("estop_latched"),
            "interrupted_slots": interrupted,
            "recurring_count": recurring_count,
        }
        facts = {
            "run_id": run_id,
            "fail_code": fail_code,
            "live_ot": ot_context,
            "recovery_sop": sop,
            "time_capsule": time_capsule,
            "living_kb": living_kb,
        }
        raw_json, usage = await self._call_gms_single_shot(
            self._settings.llm_model_track_a,
            (
                "너는 베어링 셀 Read-Only 장애 진단 코파일럿이다. 제공된 JSON 사실만 근거로 답하라. "
                "수치/원인 창작 및 제어 명령 금지. 반드시 아래 JSON 키로만 응답: "
                '{"summary_lines":["원인: ...","영향: ...","조치: ..."],"timeline_bullets":["..."],"past_case_hint":null 또는 "..."}'
            ),
            "직전 Time Capsule 인과, Living KB 과거 조치, 현재 슬롯 인터록(interrupted_slots 있으면 RESET_SLOT/RESUME_RETURN 명시)을 통합해 JSON으로 진단하라.",
            facts,
            json_mode=True,
        )
        parsed = self._parse_json_obj(raw_json)
        tools_used = ["extract_time_capsule", "query_living_kb", "get_recovery_sop"]

        past_cases = living_kb.get("past_cases") or []
        default_past = (
            f"최근 동일 장애 조치({past_cases[0].get('action_category')}): '{past_cases[0].get('operator_note')}' ({past_cases[0].get('recovery_ms', 0)}ms 복구)"
            if past_cases
            else None
        )
        default_timeline = [
            f"{st.get('ts') or '-'} · {st.get('state')} · {st.get('event')}"
            for st in time_capsule.get("steps", [])[-4:]
        ]

        if parsed and isinstance(parsed.get("summary_lines"), list) and len(parsed["summary_lines"]) >= 1:
            lines = [str(ln).strip() for ln in parsed["summary_lines"] if str(ln).strip()][:3]
            while len(lines) < 3:
                lines.append(sop["steps"][min(len(lines), len(sop["steps"]) - 1)])
            timeline_bullets = [str(b).strip() for b in (parsed.get("timeline_bullets") or default_timeline)][:4]
            past_case_hint = parsed.get("past_case_hint") or default_past
            fallback = False
            model_used = self._settings.llm_model_track_a
        else:
            last_step = time_capsule["steps"][-1] if time_capsule.get("steps") else None
            ev_hint = f"최근 상태 {last_step['state']}({last_step['event']})" if last_step else "최근 이벤트 미수신"
            slot_hint = ""
            if interrupted:
                on_amr = [s["slot"] for s in interrupted if s.get("fsm") == "ON_AMR"]
                if on_amr:
                    slot_hint = f" 중단 슬롯({','.join(on_amr)}=ON_AMR)은 START 후 'TB3 복귀 회수(RESUME_RETURN)' 또는 수동 정리 후 RESET_SLOT을 선택하세요."
                else:
                    slot_hint = " 공중 정지 슬롯은 현장 수동 정리 후 RESET_SLOT이 필요합니다."
            lines = [
                f"원인: [{sop['owner']}] {sop['cause']} ({ev_hint}).",
                f"영향: {'반복 재발(' + str(recurring_count) + '회) 감지. ' if recurring_count >= 2 else ''}사이클/배치가 정지 대기 중이며 인터록 해제 전 자동 재개되지 않습니다.",
                f"조치: {sop['steps'][0]} 확인 후 {sop['steps'][-1]}{slot_hint}",
            ]
            timeline_bullets = default_timeline
            past_case_hint = default_past
            fallback = True
            model_used = "rule-based-fallback"

        result = {
            "fail_code": fail_code,
            "summary_lines": lines,
            "timeline_bullets": timeline_bullets,
            "past_case_hint": past_case_hint,
            "time_capsule": time_capsule,
            "living_kb": living_kb,
            "tts_text": " ".join(lines),
            "tools_used": tools_used,
            "model_used": model_used,
            "token_usage": usage,
            "fallback": fallback,
            "recurring_count": recurring_count,
            "config_keys": sop.get("config_keys", []),
            "interrupted_slots": interrupted,
            "latency_ms": max(1, int(round((time.monotonic() - started) * 1000.0))),
        }
        self._diag_cache[cache_key] = (time.monotonic(), result)
        return result

    async def query(self, question: str, run_id: Optional[str] = None) -> Dict[str, Any]:
        self._check_rate_limit()
        started = time.monotonic()
        try:
            summary = await self._run_tool(
                "query_runs_summary", {"run_id": run_id, "sort_by": "dock_pos_err_desc", "limit": 10}
            )
        except Exception:
            summary = {"experiments": [], "summary": {"total_rows": 0, "ok_rows": 0, "ng_rows": 0}, "top_rows": []}

        preloaded = [("query_runs_summary", summary)]
        llm_text, tools_used, usage = await self._call_gms(
            self._settings.llm_model_track_b,
            (
                "너는 MES 데이터 질의 AI 에이전트다. 수치 창작은 절대 금지한다. "
                "Preloaded 10행 요약에 질문 대상(exp_tag 비교, 2-Slot 대기, 이벤트, 건강 점수) 수치가 없으면 "
                "포기하지 말고 반드시 query_metrics_compare, query_runs_summary, get_recent_events, get_cell_health_brief 도구를 "
                "직접 호출(Tool Calling)해 근거를 조회한 뒤 한국어로 간결하게 수치와 함께 답하라."
            ),
            f"질문: {question} (run_id 필터={run_id})",
            preloaded,
        )

        if llm_text:
            answer = llm_text.strip()
            fallback = False
            model_used = self._settings.llm_model_track_b
        else:
            s = summary["summary"]
            exp_list = ", ".join(
                f"{e['exp_tag']}({e['jig_ver']}: CYCLE {e['cycle_n']}/BATCH {e['batch_n']})"
                for e in summary["experiments"][:5]
            ) or "저장된 실험 데이터 없음"
            top_dock = next((r for r in summary["top_rows"] if r.get("dock_pos_err_mm") is not None), None)
            dock_note = (
                f"최대 도킹 위치 오차 run은 {top_dock['run_id']} ({top_dock['dock_pos_err_mm']:.3f} mm)"
                if top_dock
                else "도킹 오차 기록 없음"
            )
            answer = (
                f"[Rule-based 조회 요약] 총 {s['total_rows']}행(OK {s['ok_rows']}, NG {s['ng_rows']}). "
                f"실험 현황: {exp_list}. {dock_note}."
            )
            fallback = True
            model_used = "rule-based-fallback"

        return {
            "answer": answer,
            "supporting_data": summary,
            "tools_used": tools_used,
            "model_used": model_used,
            "token_usage": usage,
            "fallback": fallback,
            "latency_ms": max(1, int(round((time.monotonic() - started) * 1000.0))),
        }

    async def report(
        self,
        baseline_exp_tag: str,
        baseline_jig_ver: Optional[str] = None,
        target_exp_tag: Optional[str] = None,
        target_jig_ver: Optional[str] = None,
    ) -> Dict[str, Any]:
        self._check_rate_limit()
        started = time.monotonic()
        try:
            async with self._db.read_only_session() as sess:
                metrics = await compare_metrics(
                    sess,
                    baseline_exp_tag=baseline_exp_tag,
                    baseline_jig_ver=baseline_jig_ver,
                    target_exp_tag=target_exp_tag,
                    target_jig_ver=target_jig_ver,
                )
                pareto = await compute_loss_pareto(sess, exp_tag=target_exp_tag or baseline_exp_tag)
                from sqlalchemy import text as _sqlt
                sop_rows = (
                    await sess.execute(
                        _sqlt(
                            "SELECT fail_code, action_category, operator_note, sop_draft, sop_update_needed FROM incident_resolutions ORDER BY created_at DESC LIMIT 10"
                        )
                    )
                ).mappings().all()
                resolutions = [dict(r) for r in sop_rows]
        except Exception:
            metrics = {"baseline": {}, "target": None, "delta_pct": {}}
            pareto = {"total_observed_ms": 0, "buckets": [], "top_bottleneck": {}}
            resolutions = []

        facts = {"metrics": metrics, "loss_pareto": pareto, "recent_resolutions": resolutions}
        llm_text, usage = await self._call_gms_single_shot(
            self._settings.llm_model_track_b,
            (
                "너는 제조 KPI 분석·매뉴얼 개정 리포트 작성기다. 제공된 JSON 수치(metrics, loss_pareto, recent_resolutions)만 사용해 "
                "마크다운으로 ① 핵심 KPI 변화, ② 시간 손실 Pareto 병목, ③ 작업자 조치 이력 기반 매뉴얼(SOP) 개정 권고를 작성하라. 수치 창작 금지."
            ),
            f"baseline={baseline_exp_tag}/{baseline_jig_ver}, target={target_exp_tag}/{target_jig_ver} 비교 및 SOP 개정 리포트 작성",
            facts,
            json_mode=False,
        )
        tools_used = ["query_metrics_compare", "compute_loss_pareto", "incident_resolutions"]

        title = (
            f"{baseline_exp_tag} vs {target_exp_tag} 개선 요약 리포트"
            if target_exp_tag
            else f"{baseline_exp_tag} 실험 요약 리포트"
        )
        if llm_text:
            md = llm_text.strip()
            fallback = False
            model_used = self._settings.llm_model_track_b
        else:
            b = metrics.get("baseline", {})
            t = metrics.get("target")
            d = metrics.get("delta_pct", {})
            bc = b.get("counts", {})
            md_lines = [
                f"## {title} (Rule-based 템플릿)",
                f"- **Baseline (`{baseline_exp_tag}`)**: CYCLE {bc.get('cycle_n', 0)}건, BATCH {bc.get('batch_n', 0)}건, "
                f"평균 사이클 {b.get('cycle_total_ms', {}).get('avg')} ms, "
                f"도킹 오차 평균 {b.get('dock_pos_err_mm', {}).get('avg')} mm",
            ]
            if t:
                tc = t.get("counts", {})
                md_lines.append(
                    f"- **Target (`{target_exp_tag}`)**: CYCLE {tc.get('cycle_n', 0)}건, BATCH {tc.get('batch_n', 0)}건, "
                    f"평균 사이클 {t.get('cycle_total_ms', {}).get('avg')} ms (변화율 {d.get('cycle_total_ms_avg_pct')}%), "
                    f"도킹 오차 평균 {t.get('dock_pos_err_mm', {}).get('avg')} mm (변화율 {d.get('dock_pos_err_mm_avg_pct')}%)"
                )
            md = "\n".join(md_lines)
            fallback = True
            model_used = "rule-based-fallback"

        return {
            "title": title,
            "markdown": md,
            "metrics_snapshot": metrics,
            "tools_used": tools_used,
            "model_used": model_used,
            "token_usage": usage,
            "fallback": fallback,
            "latency_ms": max(1, int(round((time.monotonic() - started) * 1000.0))),
        }

    async def health_brief(
        self,
        exp_tag: Optional[str] = None,
        recent_batches: int = 12,
        live_snapshot: Optional[Dict[str, Any]] = None,
    ) -> Dict[str, Any]:
        """Proactive read-only bottleneck & drift brief (handover wait, dock drift, recurring faults)."""
        self._check_rate_limit()
        started = time.monotonic()
        try:
            health_data = await self._run_tool(
                "get_cell_health_brief",
                {"exp_tag": exp_tag, "recent_batches": recent_batches},
            )
        except Exception:
            health_data = {
                "exp_tag_filter": exp_tag or "ALL",
                "severity": "UNKNOWN",
                "warnings": ["PostgreSQL 미연결로 누적 이력 집계를 조회할 수 없습니다."],
                "cycle_n": 0,
                "batch_n": 0,
                "yield_pct": None,
                "ng_n": 0,
                "handover_wait": {"wait_events_n": 0, "wait_ratio_pct": 0.0, "wait_total_ms": 0, "wait_avg_nonzero_ms": None},
                "precision": {
                    "place_err_avg_mm": None, "place_err_p95_mm": None,
                    "dock_pos_avg_mm": None, "dock_pos_max_mm": None, "dock_pos_tol_mm": 10.0,
                    "dock_trend_delta_mm": None, "dock_yaw_max_deg": None, "dock_yaw_tol_deg": 3.0,
                },
                "faults": {"by_fail_code": {}, "recovery_n": 0, "recovery_total_ms": 0},
            }

        live_hint = {
            "cell_state": (live_snapshot or {}).get("cell_state"),
            "amr_state": (live_snapshot or {}).get("amr_state"),
            "last_fail_code": (live_snapshot or {}).get("last_fail_code"),
            "slot_a_fsm": (live_snapshot or {}).get("slot_a_fsm"),
            "slot_b_fsm": (live_snapshot or {}).get("slot_b_fsm"),
            "corridor_locked_by": (live_snapshot or {}).get("corridor_locked_by"),
        }
        facts = {"health_data": health_data, "live_ot": live_hint}
        raw_json, usage = await self._call_gms_single_shot(
            self._settings.llm_model_track_b,
            (
                "너는 스마트팩토리 생산기술·설비보전 어드바이저다. 제공된 attention_scores(4개 구역 0~100), loss_pareto, precision 수치만 근거로 답하라. "
                '반드시 JSON으로만 응답: {"brief_lines":["1. ...","2. ...","3. ..."],"top_priority_zone":"...","next_imp_proposals":["..."]}'
            ),
            f"exp_tag={exp_tag or 'ALL'} 라인 Attention Score Top 1, 손실 Pareto 병목, 다음 imp 개선 제안 2건을 JSON 브리핑하라.",
            facts,
            json_mode=True,
        )
        parsed = self._parse_json_obj(raw_json)
        tools_used = ["get_cell_health_brief", "compute_attention_scores", "compute_loss_pareto"]
        top_zone = (health_data.get("attention_scores") or {}).get("top_zone") or {}
        top_loss = (health_data.get("loss_pareto") or {}).get("top_bottleneck") or {}

        if parsed and isinstance(parsed.get("brief_lines"), list) and len(parsed["brief_lines"]) >= 1:
            brief_lines = [str(ln).strip() for ln in parsed["brief_lines"] if str(ln).strip()][:4]
            top_priority_zone = str(parsed.get("top_priority_zone") or top_zone.get("label", "-"))
            next_imp_proposals = [str(x).strip() for x in (parsed.get("next_imp_proposals") or [])][:3]
            fallback = False
            model_used = self._settings.llm_model_track_b
        else:
            p = health_data["precision"]
            w = health_data["handover_wait"]
            warns = health_data.get("warnings") or ["특이 경고 없음 (허용 오차 및 슬롯 교대 정상 범위)"]
            yield_str = f"{health_data['yield_pct']}%" if health_data.get("yield_pct") is not None else "-"
            top_priority_zone = f"{top_zone.get('label', '-')} ({top_zone.get('score', 0)}점 · {top_zone.get('grade', 'NORMAL')})"
            next_imp_proposals = [
                f"손실 1위 '{top_loss.get('label', '-')}' ({top_loss.get('pct', 0)}%) 개선 → {top_loss.get('config_hint', 'config.yaml 점검')}"
            ] if top_loss else []
            brief_lines = [
                f"[{health_data['severity']}] 최우선 구역: {top_priority_zone} · CYCLE {health_data['cycle_n']}건(양품률 {yield_str}), BATCH {health_data['batch_n']}건.",
                f"병목/정밀도: 2-Slot 대기 {w['wait_events_n']}건({w['wait_ratio_pct']}%), 도킹 평균/최대 {p['dock_pos_avg_mm']}/{p['dock_pos_max_mm']}mm (허용 {p['dock_pos_tol_mm']}mm).",
                f"권고: {' · '.join(warns[:2])}",
            ]
            fallback = True
            model_used = "rule-based-fallback"

        return {
            "severity": health_data["severity"],
            "warnings": health_data.get("warnings", []),
            "brief_lines": brief_lines,
            "top_priority_zone": top_priority_zone,
            "next_imp_proposals": next_imp_proposals,
            "health_snapshot": health_data,
            "tools_used": tools_used,
            "model_used": model_used,
            "token_usage": usage,
            "fallback": fallback,
            "latency_ms": max(1, int(round((time.monotonic() - started) * 1000.0))),
        }
