"""Read-Only Monitoring & Diagnostic AI Agent (API-13~15, TOOL-01~04) with Rule-based fallback."""

from __future__ import annotations

import asyncio
import json
import time
from collections import deque
from typing import Any, Deque, Dict, List, Optional, Tuple

from openai import AsyncOpenAI

from .analytics import compare_metrics, query_events, runs_summary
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
]


class RateLimitExceeded(Exception):
    pass


class MonitoringAgent:
    """Read-Only AI Agent with strict 5s wall-clock cap, 10s diagnosis cache, and Rule-based fallback."""

    def __init__(self, db: Database, settings: Settings) -> None:
        self._db = db
        self._settings = settings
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
        raise ValueError(f"Unknown read-only tool: {name}")

    async def _call_gms(
        self, model: str, system_prompt: str, user_prompt: str, preloaded: List[Tuple[str, Dict[str, Any]]]
    ) -> Tuple[Optional[str], List[str], Dict[str, int]]:
        """Invoke SSAFY GMS OpenAI-compatible proxy inside wall-clock timeout; returns (text, tools, usage)."""
        if not self._settings.gms_api_key:
            return None, [t for t, _ in preloaded], {"prompt": 0, "completion": 0}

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
                resp = await client.chat.completions.create(
                    model=model,
                    messages=messages,
                    tools=_OPENAI_TOOLS,
                    temperature=0.1,
                )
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

    async def diagnose(self, run_id: Optional[str], fail_code: str, window_events: int = 15) -> Dict[str, Any]:
        self._check_rate_limit()
        cache_key = (run_id, fail_code)
        now = time.monotonic()
        cached = self._diag_cache.get(cache_key)
        if cached and (now - cached[0]) <= 10.0:
            return cached[1]

        started = time.monotonic()
        sop = RECOVERY_SOP.get(fail_code, RECOVERY_SOP["COM_TIMEOUT"])
        try:
            ev_data = await self._run_tool(
                "get_recent_events", {"run_id": run_id, "limit": window_events, "fail_code_only": False}
            )
        except Exception:
            ev_data = {"events": []}

        preloaded = [("get_recent_events", ev_data), ("get_recovery_sop", sop)]
        llm_text, tools_used, usage = await self._call_gms(
            self._settings.llm_model_track_a,
            "너는 스마트팩토리 관제·진단 AI 에이전트다. 제공된 읽기 전용 데이터와 SOP만 근거로 정확히 3줄(원인/영향/조치)의 한국어 가이드를 출력하라. 수치 창작과 제어 지시 금지.",
            f"run_id={run_id}, fail_code={fail_code} 에 대한 3줄 진단 및 복구 안내를 작성하라.",
            preloaded,
        )

        if llm_text:
            lines = [ln.strip("- •").strip() for ln in llm_text.splitlines() if ln.strip()][:3]
            while len(lines) < 3:
                lines.append(sop["steps"][min(len(lines), len(sop["steps"]) - 1)])
            fallback = False
            model_used = self._settings.llm_model_track_a
        else:
            last_ev = ev_data["events"][0] if ev_data.get("events") else None
            ev_hint = (
                f"최근 상태 {last_ev['state']}({last_ev['event']})"
                if last_ev
                else "최근 이벤트 미수신"
            )
            lines = [
                f"원인: [{sop['owner']}] {sop['cause']} ({ev_hint}).",
                f"영향: 현재 사이클/배치가 ERROR 상태에 대기 중이며 안전 확인 전까지 자동 재개되지 않습니다.",
                f"조치: {sop['steps'][0]} 확인 후 {sop['steps'][-1]}",
            ]
            fallback = True
            model_used = "rule-based-fallback"

        result = {
            "fail_code": fail_code,
            "summary_lines": lines,
            "tts_text": " ".join(lines),
            "tools_used": tools_used,
            "model_used": model_used,
            "token_usage": usage,
            "fallback": fallback,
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
            "너는 MES 데이터 질의 AI 에이전트다. 제공된 도구 결과와 수치만 사용해 한국어로 간결하게 답하라. 수치 창작 금지.",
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
            metrics = await self._run_tool(
                "query_metrics_compare",
                {
                    "baseline_exp_tag": baseline_exp_tag,
                    "baseline_jig_ver": baseline_jig_ver,
                    "target_exp_tag": target_exp_tag,
                    "target_jig_ver": target_jig_ver,
                },
            )
        except Exception:
            metrics = {"baseline": {}, "target": None, "delta_pct": {}}

        preloaded = [("query_metrics_compare", metrics)]
        llm_text, tools_used, usage = await self._call_gms(
            self._settings.llm_model_track_b,
            "너는 제조 KPI 분석 리포트 작성기다. 제공된 JSON 수치만 사용해 마크다운 전후 비교 요약 초안을 작성하라.",
            f"baseline={baseline_exp_tag}/{baseline_jig_ver}, target={target_exp_tag}/{target_jig_ver} 비교 리포트 작성",
            preloaded,
        )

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
