"""발표 v6: docs/00~08과 결정·작업 로그, logs/exp 기록만 근거로 새로 만든 발표자료.

실행: python build_deck.py   (python-pptx 필요)
출력: 발표_v6.pptx, 발표_대본_v6.md
"""
from pathlib import Path

from pptx import Presentation
from pptx.dml.color import RGBColor
from pptx.enum.shapes import MSO_CONNECTOR, MSO_SHAPE
from pptx.enum.text import MSO_ANCHOR, PP_ALIGN
from pptx.util import Inches, Pt

HERE = Path(__file__).resolve().parent
CAP = HERE.parent / "captures"
IMG = HERE.parent / "deck" / "img"

FONT = "맑은 고딕"
NAVY = RGBColor(0x14, 0x21, 0x3D)
TEAL = RGBColor(0x0B, 0x7A, 0x75)
ORANGE = RGBColor(0xD9, 0x48, 0x0F)
GRAY = RGBColor(0x5F, 0x67, 0x73)
LIGHT = RGBColor(0xF3, 0xF5, 0xF8)
LINE = RGBColor(0xD0, 0xD5, 0xDD)
WHITE = RGBColor(0xFF, 0xFF, 0xFF)
DARK = RGBColor(0x1B, 0x1F, 0x27)

NK = "임나경"
JH = "강주호"

prs = Presentation()
prs.slide_width = Inches(13.333)
prs.slide_height = Inches(7.5)
BLANK = prs.slide_layouts[6]
SCRIPT = []  # (번호, 제목, 발표자, 초, 대본, 영상)


def text(slide, x, y, w, h, body, size=18, bold=False, color=NAVY, align=PP_ALIGN.LEFT,
         anchor=MSO_ANCHOR.TOP, spacing=1.15):
    box = slide.shapes.add_textbox(Inches(x), Inches(y), Inches(w), Inches(h))
    tf = box.text_frame
    tf.word_wrap = True
    tf.vertical_anchor = anchor
    for m in ("margin_left", "margin_right", "margin_top", "margin_bottom"):
        setattr(tf, m, Inches(0.05))
    lines = body if isinstance(body, list) else [body]
    for i, line in enumerate(lines):
        p = tf.paragraphs[0] if i == 0 else tf.add_paragraph()
        p.alignment = align
        p.line_spacing = spacing
        if isinstance(line, tuple):
            line, opt = line
        else:
            opt = {}
        r = p.add_run()
        r.text = line
        r.font.name = FONT
        r.font.size = Pt(opt.get("size", size))
        r.font.bold = opt.get("bold", bold)
        r.font.color.rgb = opt.get("color", color)
        p.space_after = Pt(opt.get("after", 6))
    return box


def rect(slide, x, y, w, h, fill=LIGHT, line=None, shape=MSO_SHAPE.ROUNDED_RECTANGLE):
    s = slide.shapes.add_shape(shape, Inches(x), Inches(y), Inches(w), Inches(h))
    s.fill.solid()
    s.fill.fore_color.rgb = fill
    if line is None:
        s.line.fill.background()
    else:
        s.line.color.rgb = line
        s.line.width = Pt(1.25)
    s.shadow.inherit = False
    if shape == MSO_SHAPE.ROUNDED_RECTANGLE:
        s.adjustments[0] = 0.08
    return s


def card(slide, x, y, w, h, head, body, head_color=TEAL, size=14, fill=LIGHT):
    rect(slide, x, y, w, h, fill=fill)
    text(slide, x + 0.15, y + 0.1, w - 0.3, 0.45, head, size=size + 2, bold=True, color=head_color)
    text(slide, x + 0.15, y + 0.58, w - 0.3, h - 0.65, body, size=size, color=NAVY)


def stat(slide, x, y, w, before, after, label, note="", size=26):
    rect(slide, x, y, w, 1.55, fill=LIGHT)
    text(slide, x + 0.15, y + 0.08, w - 0.3, 0.35, label, size=13, bold=True, color=GRAY)
    text(slide, x + 0.15, y + 0.42, w - 0.3, 0.7,
         [(f"{before}  →  {after}", {"size": size, "bold": True, "color": ORANGE})])
    if note:
        text(slide, x + 0.15, y + 1.08, w - 0.3, 0.4, note, size=11, color=GRAY)


def arrow(slide, x1, y1, x2, y2, color=GRAY):
    c = slide.shapes.add_connector(MSO_CONNECTOR.STRAIGHT, Inches(x1), Inches(y1), Inches(x2), Inches(y2))
    c.line.color.rgb = color
    c.line.width = Pt(2)
    c.line.end_arrowhead = None
    ln = c.line._get_or_add_ln()
    tail = ln.makeelement("{http://schemas.openxmlformats.org/drawingml/2006/main}tailEnd", {"type": "triangle"})
    ln.append(tail)
    return c


def picture(slide, path, x, y, w=None, h=None):
    kw = {}
    if w:
        kw["width"] = Inches(w)
    if h:
        kw["height"] = Inches(h)
    return slide.shapes.add_picture(str(path), Inches(x), Inches(y), **kw)


def video_box(slide, x, y, w, h, filename, seconds):
    rect(slide, x, y, w, h, fill=DARK, shape=MSO_SHAPE.RECTANGLE)
    text(slide, x, y + h / 2 - 0.75, w, 1.5,
         [("▶ 영상 넣을 자리", {"size": 24, "bold": True, "color": WHITE}),
          (f"{filename}  ·  {seconds}초", {"size": 16, "color": WHITE}),
          ("삽입 > 비디오 > 이 디바이스 · 이 상자 크기에 맞춘 뒤 '자동 재생' 설정", {"size": 12, "color": LINE})],
         align=PP_ALIGN.CENTER)


def new(title, who, seconds, script, sub="", video=None, appendix=False):
    s = prs.slides.add_slide(BLANK)
    n = len(prs.slides)
    rect(s, 0, 0, 13.333, 0.12, fill=TEAL, shape=MSO_SHAPE.RECTANGLE)
    text(s, 0.6, 0.35, 10.6, 0.7, title, size=30, bold=True)
    if sub:
        text(s, 0.6, 1.02, 11.5, 0.45, sub, size=16, color=GRAY)
    tag = "부록" if appendix else f"{seconds}초"
    text(s, 10.6, 0.42, 2.2, 0.4, tag, size=12, color=GRAY, align=PP_ALIGN.RIGHT)
    text(s, 12.2, 7.02, 0.8, 0.3, str(n), size=11, color=GRAY, align=PP_ALIGN.RIGHT)
    s.notes_slide.notes_text_frame.text = f"[{who} · {seconds}초]\n{script}" if not appendix else script
    if not appendix:
        SCRIPT.append((n, title, who, seconds, script, video))
    return s


# ───────────────────────── 1. 표지 ─────────────────────────
s = prs.slides.add_slide(BLANK)
rect(s, 0, 0, 13.333, 7.5, fill=NAVY, shape=MSO_SHAPE.RECTANGLE)
picture(s, CAP / "photo_cell.jpg", 7.9, 1.0, h=5.5)
text(s, 0.7, 1.5, 7.0, 0.5, "SSAFY 로봇 트랙 · 2026.12.09 ~ 12.24", size=16, color=LINE)
text(s, 0.7, 2.1, 7.0, 2.2,
     [("베어링 비전 검사와", {"size": 38, "bold": True, "color": WHITE}),
      ("AMR 배치 이송 자동화", {"size": 38, "bold": True, "color": WHITE})], spacing=1.1)
text(s, 0.7, 4.0, 7.0, 0.9, ["컨베이어 · D435i · SO-101 · Dobot · TurtleBot3를", "하나의 공정으로 잇고, 결과를 로그 숫자로 증명했습니다."],
     size=17, color=LINE)
text(s, 0.7, 5.6, 7.0, 0.5, "임나경 · 강주호", size=22, bold=True, color=WHITE)
_script1 = "안녕하세요. 베어링 비전 검사와 AMR 배치 이송 자동화 시스템을 발표할 강주호입니다. 임나경 님과 함께 만들었습니다."
s.notes_slide.notes_text_frame.text = f"[{JH} · 10초]\n{_script1}"
SCRIPT.append((1, "표지", JH, 10, _script1, None))

# ───────────────────────── 2. 문제와 목표 ─────────────────────────
s = new("무엇을 풀려고 했나", JH, 35,
        "베어링 후공정에는 네 가지 문제가 있습니다. 크기가 비슷한 다른 규격이 섞이고, 표면 불량이 다음 공정으로 넘어가고, "
        "트레이가 가득 차면 라인이 멈추고, 이송 로봇이 설 때마다 위치가 조금씩 어긋납니다. "
        "저희 목표는 두 가지였습니다. 공급부터 이송까지 끊기지 않고 이어지게 하는 것, "
        "그리고 좋아졌다는 것을 로그 숫자로 증명하는 것입니다.",
        sub="베어링 후공정의 네 가지 문제")
probs = [("규격 혼입", "지름 차이 2~3mm인\n606 · 607 · 608이 섞임"),
         ("불량 유출", "표면 불량이\n다음 공정으로 넘어감"),
         ("만재 대기", "트레이가 차면\n적재 로봇이 멈춤"),
         ("정차 오차", "이송 로봇이 설 때마다\n위치가 어긋남")]
for i, (h, b) in enumerate(probs):
    card(s, 0.6 + i * 3.08, 1.75, 2.88, 1.75, h, b, head_color=ORANGE, size=15)
rect(s, 0.6, 3.95, 12.13, 2.55, fill=NAVY)
text(s, 0.9, 4.1, 11.5, 0.5, "목표", size=16, bold=True, color=LINE)
text(s, 0.9, 4.6, 11.5, 1.8,
     [("1. 공급 → 검사 → 적재 → 이송이 끊기지 않고 이어진다", {"size": 24, "bold": True, "color": WHITE, "after": 12}),
      ("2. 개선 전후를 로그 숫자로 증명한다", {"size": 24, "bold": True, "color": WHITE})])

# ───────────────────────── 3. 시스템 구성 ─────────────────────────
s = new("시스템 구성: 컴퓨터 5대, 제공 장비 5종 전부 사용", JH, 40,
        "제공받은 하드웨어 다섯 가지를 모두 공정에 넣었습니다. 컴퓨터는 다섯 대입니다. "
        "노트북은 작업 지시와 관제, 진단 AI를 맡습니다. 현장 쪽은 젯슨이 카메라 검사와 SO-101을, "
        "중앙 라즈베리파이가 두봇과 공정 순서, 기록을 맡고, 컨베이어와 터틀봇은 각자의 보드가 움직입니다. "
        "핵심은 사무 쪽과 현장 쪽을 나눈 것입니다. 둘 사이는 HTTP로만 이어지도록 설계해서, "
        "노트북이 꺼져도 현장 기록은 남습니다.",
        sub="사무(IT)와 현장(OT)을 나누고, 둘 사이는 HTTP로만 연결")
rect(s, 4.2, 1.65, 4.9, 1.25, fill=NAVY)
text(s, 4.35, 1.72, 4.6, 0.4, "① 노트북 (IT)", size=17, bold=True, color=WHITE)
text(s, 4.35, 2.15, 4.6, 0.7, "경량 MES(FastAPI · Vue) · PostgreSQL · 진단 AI", size=14, color=LINE)
arrow(s, 6.65, 2.9, 6.65, 3.75, color=ORANGE)
text(s, 6.8, 3.1, 4.5, 0.4, "HTTP만 사용 (작업 지시 ↓ · 로그 ↑)", size=13, bold=True, color=ORANGE)
rect(s, 0.6, 3.75, 12.13, 3.0, fill=LIGHT, line=LINE)
text(s, 0.8, 3.8, 4, 0.4, "현장 (OT)", size=14, bold=True, color=GRAY)
nodes = [("② 젯슨", "D435i 카메라 검사\nSO-101 집기 · 적재", "ROS 2"),
         ("③ 중앙 RPi", "공정 순서 · 슬롯 관리\n로그 기록 · Dobot", "지휘"),
         ("④ 컨베이어 RPi", "스텝모터 1개씩 공급\n후 정지", "Modbus TCP"),
         ("⑤ TurtleBot3", "트레이 이송\n마커 정밀 도킹", "ROS 2")]
for i, (h, b, link) in enumerate(nodes):
    x = 0.85 + i * 3.0
    fill = TEAL if i == 1 else WHITE
    hc = WHITE if i == 1 else TEAL
    bc = WHITE if i == 1 else NAVY
    rect(s, x, 4.3, 2.7, 1.75, fill=fill, line=LINE)
    text(s, x + 0.12, 4.36, 2.5, 0.4, h, size=17, bold=True, color=hc)
    text(s, x + 0.12, 4.82, 2.5, 1.1, b, size=14, color=bc)
    text(s, x + 0.12, 6.15, 2.5, 0.4, link, size=12, bold=True, color=GRAY)

# ───────────────────────── 4. 공정 흐름과 역할 ─────────────────────────
s = new("공정 흐름과 역할 분담", JH, 60,
        "공정은 일곱 단계입니다. 컨베이어가 베어링을 한 개 보내고 멈추면, 카메라가 검사하고, "
        "SO-101이 양품은 트레이에, 불량은 불량 구역에 놓습니다. 트레이 여섯 칸이 차면 두봇이 터틀봇 위로 올리고, "
        "터틀봇이 옮긴 뒤 돌아와 정밀하게 정차하면 두봇이 빈 트레이를 제자리에 돌려놓습니다. "
        "역할은 이렇게 나눴습니다. 임나경 님은 실물이 오기 전 시뮬레이션 검증과 시험 자동화, 그리고 실물 신호를 받는 디지털 트윈을 맡았고, "
        "저는 중앙 제어와 MES, 검사 모델, 로봇 실물 구동을 맡았습니다. "
        "SO-101 실물은 처음에 임나경 님 담당이었지만, 현장에서 보정을 끝내지 못해 제 프로그램으로 구동했습니다. "
        "서로 다른 AI 코딩 도구를 썼기 때문에, 공통 규칙 문서와 자동 검사로 상대 폴더를 건드리지 못하게 했습니다.")
steps = ["공급\n컨베이어", "검사\nD435i", "적재\nSO-101", "만재\n6칸", "상차\nDobot", "이송 · 도킹\nTurtleBot3", "반납\nDobot"]
for i, st in enumerate(steps):
    x = 0.6 + i * 1.76
    rect(s, x, 1.45, 1.5, 1.1, fill=TEAL if i in (1,) else LIGHT, line=LINE)
    text(s, x, 1.52, 1.5, 1.0, st, size=14, bold=True, color=WHITE if i == 1 else NAVY, align=PP_ALIGN.CENTER,
         anchor=MSO_ANCHOR.MIDDLE)
    if i < 6:
        arrow(s, x + 1.52, 2.0, x + 1.74, 2.0)
text(s, 0.6, 2.62, 12, 0.4, "양품은 트레이 A · B에 번갈아 적재, 불량은 불량 구역으로 분리. 베어링 1개 = 로그 1줄(CYCLE), 트레이 이송 1회 = 1줄(BATCH)",
     size=13, color=GRAY)
card(s, 0.6, 3.25, 5.95, 2.75, f"{NK}",
     ["실물 도착 전 시뮬레이션 검증", "  Gazebo + 실물 젯슨 보드 연동", "자동 시험 1,975건", "디지털 트윈 (Gazebo · RoboDK)",
      "현장 네트워크 · 시각 동기화"], size=15)
card(s, 6.78, 3.25, 5.95, 2.75, f"{JH}",
     ["중앙 상태 머신 · 로그 · 경량 MES", "비전 검사 (치수 계측 + YOLO)", "진단 AI 에이전트",
      "SO-101 · Dobot · TurtleBot3 실물 구동", "5-노드 실물 통합"], size=15)
rect(s, 0.6, 6.12, 12.13, 0.72, fill=NAVY)
text(s, 0.8, 6.16, 11.8, 0.65,
     [("SO-101 실물: 계획은 임나경 → 현장 보정을 끝내지 못해 강주호 프로그램으로 구동", {"size": 13, "color": WHITE, "after": 2}),
      ("협업 규칙: 공통 규칙 문서(AGENTS.md) + PR 자동 검사로 상대 폴더 수정 차단, 문제를 찾으면 원인과 수정안을 전달", {"size": 13, "color": WHITE})],
     spacing=1.0)

# ───────────────────────── 13. 검증과 협업 ─────────────────────────
s = new("실물 전 검증과 현장 준비", JH, 38,
        "실물이 오기 전에는 시뮬레이션으로 검증했습니다. 젯슨 보드는 실물을 쓰고 카메라와 로봇 팔은 Gazebo로 대신해, "
        "자동 시험을 1,975건까지 늘렸습니다. 이 과정에서, 정지 명령 직후 늦게 도착한 응답 때문에 공정이 다시 움직이는 문제를 찾았습니다. "
        "16가지 경우 중 통과가 0건이었는데, 수정 뒤에는 16건 모두 통과했습니다. "
        "현장에서는 중앙 보드가 무선 쪽으로 신호를 내보내지 않는 문제를 찾아 설정을 고쳤습니다.",
        sub="실물을 움직이기 전에 문제를 먼저 찾았다")
stat(s, 0.6, 1.7, 3.9, "0/16", "16/16", "정지 직후 늦은 응답 시험", "시뮬레이션에서 발견 → 수정 (12/17)")
stat(s, 4.72, 1.7, 3.9, "20", "1,975건", "자동 시험 (파트 A)", "Gazebo + 실물 젯슨 보드")
stat(s, 8.84, 1.7, 3.9, "0건", "48건", "노트북이 받은 중앙 신호", "USB · 무선 동시 연결 설정 수정 (24초)")
card(s, 0.6, 3.5, 5.95, 2.3, "실물 전 검증",
     ["2시간 연속 시험: 신호 114,574쌍, 누락 0", "트레이 36가지 경로 물리 시험 통과",
      "실물 젯슨 + 모의 카메라로 36개 적재 모의"], size=14)
card(s, 6.78, 3.5, 5.95, 2.3, "현장 준비 중 찾은 문제",
     ["중앙 보드가 무선으로 신호를 내보내지 않음 → 설정 수정", "젯슨 시계 초기화 → 중앙 보드와 동기화(차이 10 ms 이내)",
      "카메라가 켜진 직후 촬영 실패 → 시작 대기 시간 추가"], size=14)

# ───────────────────────── 5. 최종 시연 영상 ─────────────────────────
s = new("실물 시연: 만재부터 반납까지", JH, 45,
        "실물 영상입니다. 발표 시간에 맞추려고 트레이 다섯 칸은 미리 채워 두고 마지막 한 개부터 보여드립니다. "
        "컨베이어가 멈추고, 카메라가 607 양품으로 판정하고, SO-101이 여섯 번째 칸에 놓습니다. "
        "만재가 되자 두봇이 트레이를 터틀봇에 올리고, 터틀봇이 이동했다가 돌아와 도킹합니다. "
        "이때 도킹 오차는 2.24밀리미터였습니다. 두봇이 트레이를 원래 자리에 돌려놓으면 한 배치가 끝납니다. "
        "오류 없이 252초에 끝났습니다.",
        video="편집본/최종시연_나란히_38초.mp4")
video_box(s, 0.6, 1.3, 8.6, 4.84, "최종시연_나란히_38초.mp4", 38)
text(s, 0.6, 6.2, 8.6, 0.6, "시간 제한 때문에 5칸을 미리 채우고 마지막 1개부터 촬영. 12칸 각각의 집기 · 적재는 12/22에 따로 확인(12/12).",
     size=12, color=GRAY)
rows = [("배치 전체", "252초"), ("도킹 오차", "2.24 mm"), ("도킹 각도", "0.05°"), ("오류 코드", "NONE")]
for i, (k, v) in enumerate(rows):
    rect(s, 9.5, 1.3 + i * 1.22, 3.23, 1.08, fill=LIGHT)
    text(s, 9.65, 1.36 + i * 1.22, 3.0, 0.35, k, size=13, bold=True, color=GRAY)
    text(s, 9.65, 1.7 + i * 1.22, 3.0, 0.6, v, size=26, bold=True, color=ORANGE)
text(s, 9.5, 6.2, 3.23, 0.6, "logs/exp/demo_full_6slot_final\n허용 기준 10 mm · 3°", size=11, color=GRAY)

# ───────────────────────── 6. AI ① 비전 검사 ─────────────────────────
s = new("AI ① 비전 검사: 치수는 OpenCV, 표면은 YOLO", JH, 50,
        "검사는 두 단계입니다. 먼저 OpenCV로 바깥지름을 잽니다. 카메라가 비스듬해서 베어링이 타원으로 보이고 "
        "위치마다 크기가 달라졌는데, 타원의 긴 축과 위치별 보정을 써서, 정상품 40장 중 25장만 맞던 것을 40장 전부 맞췄습니다. "
        "17.9에서 20.4밀리미터 사이만 607로 통과시킵니다. 다음으로 YOLO 분류 모델이 표면 불량을 봅니다. "
        "모델 네 가지를 같은 조건으로 비교해 YOLOv8s를 골랐고, 학습에 쓰지 않은 불량 16건 중 처음에는 14건, "
        "놓친 원인을 고친 뒤에는 15건을 잡았습니다.",
        sub="607ZZ만 양품. 606 · 608은 규격 불량, 표면에 흠이 있으면 표면 불량")
card(s, 0.6, 1.6, 3.4, 2.2, "1단계 · 치수 (OpenCV)",
     ["타원 긴 축 × 위치별 보정", "17.9 ~ 20.4 mm만 607ZZ 통과"], size=14)
card(s, 0.6, 3.95, 3.4, 2.7, "2단계 · 표면 (YOLOv8s-cls)",
     ["정상 / 불량 2분류", "베어링만 잘라 224px로 확대", "실물 불량 16장 + 합성 결함"], size=14)
stat(s, 4.2, 1.6, 3.2, "25/40", "40/40", "치수 판정 (정상 40장)", "1차원 보정 → 2차원 보정", size=21)
stat(s, 4.2, 3.3, 3.2, "0.594", "0.969", "모델 선정 AUC", "YOLO11n → YOLOv8s · 처음 보는 26장", size=21)
stat(s, 4.2, 5.0, 3.2, "14/16", "15/16", "처음 보는 불량 16건", "안쪽 링 결함을 합성에 추가", size=21)
picture(s, CAP / "code_vision_inference.png", 7.6, 1.6, w=5.13)
text(s, 7.6, 4.08, 5.13, 0.4, "d435i_inspect_service.py · 불량 확률이 기준 이상이면 NG", size=11, color=GRAY)
picture(s, CAP / "result_607_defect_ng.jpg", 8.6, 4.5, w=3.85)

# ───────────────────────── 7. 현장 문제 ─────────────────────────
s = new("현장에서 생긴 문제: 멀쩡한 베어링을 불량으로 판정", JH, 35,
        "그런데 젯슨에 올리자 멀쩡한 베어링을 불량이라고 했습니다. 정지한 정상품을 다섯 번 찍었는데 두 번만 통과했습니다. "
        "원인은 카메라 영상의 미세한 노이즈를 흠집으로 본 것이었습니다. 실제 카메라 수준의 노이즈를 학습 데이터에 넣어 "
        "다시 학습했더니 열 번 중 열 번 통과했고, 불량 확률 평균은 0.57에서 0.02로 내려갔습니다. "
        "카메라를 계속 열어 두도록 바꿔서 검사 시간도 906밀리초에서 107밀리초로 줄였습니다.",
        sub="원인: 카메라 영상의 미세한 노이즈를 흠집으로 봄 → 같은 노이즈를 학습에 넣어 재학습")
stat(s, 0.6, 1.7, 4.0, "2/5", "10/10", "정지한 정상품 통과", "젯슨 실물 카메라, 연속 촬영")
stat(s, 0.6, 3.4, 4.0, "0.573", "0.022", "정상품의 불량 확률 평균", "낮을수록 좋음")
stat(s, 0.6, 5.1, 4.0, "906ms", "107ms", "검사 1회 시간", "중앙 RPi → 젯슨 ROS 2 호출 5회 평균")
picture(s, CAP / "code_vision_noise_augment.png", 4.9, 1.7, w=7.83)
text(s, 4.9, 5.5, 7.83, 0.8, "train_v3_noise_robust.py · 정상과 불량 양쪽에 실제 카메라 수준의 노이즈(σ 1.5~6.5)를 넣는 부분",
     size=12, color=GRAY)

# ───────────────────────── 8. AI 판단 → 동작 영상 ─────────────────────────
s = new("AI 판정이 로봇 동작을 바꾼다", JH, 45,
        "검사 결과가 로봇 동작을 바꾸는 장면입니다. 같은 벨트에 세 가지를 올렸습니다. "
        "608은 지름 22.19밀리미터로 크고, 606은 17.25밀리미터로 작아서 규격 불량입니다. "
        "세 번째는 지름은 정상인 607인데 표면에 표시가 있어 불량 확률 1.0이 나왔습니다. "
        "세 경우 모두 SO-101이 트레이가 아니라 불량 구역에 내려놓고, 트레이 수량은 그대로입니다. "
        "벨트가 비어 있으면 로봇은 움직이지 않습니다.",
        video="편집본/3가지비교_나란히_38초.mp4")
video_box(s, 0.6, 1.3, 8.6, 4.84, "3가지비교_나란히_38초.mp4", 38)
ng = [("608ZZ", "22.19 mm", "크다 → 규격 불량"), ("606ZZ", "17.25 mm", "작다 → 규격 불량"),
      ("607ZZ", "불량 확률 1.00", "지름 19.00 mm 정상 → 표면 불량")]
for i, (k, v, d) in enumerate(ng):
    rect(s, 9.5, 1.3 + i * 1.63, 3.23, 1.48, fill=LIGHT)
    text(s, 9.65, 1.36 + i * 1.63, 3.0, 0.35, k, size=14, bold=True, color=GRAY)
    text(s, 9.65, 1.7 + i * 1.63, 3.0, 0.55, v, size=24, bold=True, color=ORANGE)
    text(s, 9.65, 2.3 + i * 1.63, 3.0, 0.4, d, size=12, color=NAVY)
text(s, 0.6, 6.2, 12.1, 0.6, "세 경우 모두 불량 구역에 내려놓음 · 트레이 수량 변화 없음 · 빈 벨트는 로봇 미구동 (logs/exp/demo_ng_clips)",
     size=12, color=GRAY)

# ───────────────────────── 9. 충돌 방지와 도킹 ─────────────────────────
s = new("로봇끼리 부딪히지 않게, 정확히 서게", JH, 45,
        "로봇 두 대가 같은 트레이 위에서 일하기 때문에 충돌을 막아야 했습니다. 실제로 통합 시험 중 한 번 부딪혔고, "
        "그 뒤로는 두봇이 움직이기 전에 SO-101의 관절 값을 직접 읽어 비켜 있는지 확인하고, 아니면 중단하도록 했습니다. "
        "반대 방향도 같습니다. 터틀봇 도킹은 처음 방식으로는 12.5밀리미터 어긋나 실패했습니다. "
        "열린 곳에서 방향을 먼저 맞추고 가이드 안으로는 직진만 하도록 바꿔서, 다섯 번 모두 성공했고 평균 오차는 1.02밀리미터입니다. "
        "허용 기준은 10밀리미터입니다.")
card(s, 0.6, 1.4, 5.95, 2.55, "충돌 방지: 서로의 위치를 읽고 나서 움직인다",
     ["12/22 통합 시험 중 SO-101과 Dobot이 1회 충돌", "→ Dobot 진입 전 SO-101 관절 값 확인 (pan ≤ 1120)",
      "→ SO-101 진입 전 Dobot 위치 확인 (Y ≤ −140 mm)", "조건이 안 맞으면 즉시 중단"], size=14)
card(s, 0.6, 4.1, 5.95, 2.3, "2-슬롯 교대 적재",
     ["트레이 A가 차면 B에 이어서 적재", "슬롯마다 6가지 상태로 소유권 관리", "시뮬레이션에서 전체 상태 전이 검증"], size=14)
card(s, 6.78, 1.4, 5.95, 2.55, "도킹: 밖에서 맞추고 안에서는 직진",
     ["처음: 가이드 안에서 회전 → 벽에 닿음", "개선: 열린 곳에서 정렬 → 가이드 안은 직진만",
      "마커 인식을 한 가지 계산 방식으로 고정"], size=14)
stat(s, 6.78, 4.1, 3.75, "12.53", "1.02 mm", "도킹 오차", "실패 → 5회 모두 성공(평균)")
rect(s, 10.68, 4.1, 2.05, 1.55, fill=LIGHT)
text(s, 10.8, 4.18, 1.9, 0.35, "허용 기준", size=13, bold=True, color=GRAY)
text(s, 10.8, 4.55, 1.9, 0.7, "10 mm · 3°", size=20, bold=True, color=NAVY)
text(s, 10.8, 5.18, 1.9, 0.4, "최종 주행 2.24 mm", size=11, color=GRAY)
text(s, 6.78, 5.8, 5.95, 0.8, "1.02 mm는 12/21 도킹 단독 5회 평균, 재부팅 뒤 재측정은 1.64 mm.\n트레이를 싣고 왕복한 최종 통합 주행에서는 2.24 mm.",
     size=12, color=GRAY)

# ───────────────────────── 10. 로그와 MES ─────────────────────────
s = new("모든 동작을 기록하고 한 화면에서 본다", JH, 35,
        "모든 동작은 현장에서 먼저 파일로 남습니다. 베어링 하나가 한 줄, 트레이 이송 한 번이 한 줄입니다. "
        "이 기록을 노트북 데이터베이스로 보내는데, 서버를 강제로 꺼도 현장 기록은 남고, 다시 켜면 빠진 것만 이어서 들어갑니다. "
        "시험에서 유실 0건, 중복 0건이었습니다. 화면에서는 작업 지시, 슬롯 수량, 실시간 이벤트를 한눈에 봅니다.",
        sub="현장 파일이 원본, 데이터베이스는 사본. 서버가 꺼져도 기록은 남는다")
picture(s, IMG / "mes_ui.jpg", 0.6, 1.65, w=7.6)
text(s, 0.6, 5.95, 7.6, 0.6, "경량 MES 화면(12/23 실물 촬영): 작업 지시 · 슬롯 A 3/6 · 실시간 이벤트에 지름과 불량 확률 표시",
     size=12, color=GRAY)
card(s, 8.45, 1.65, 4.28, 1.75, "기록 형식 고정", ["runs.csv 15열 · events.jsonl 10키", "오류 코드 6종만 사용"], size=14)
card(s, 8.45, 3.55, 4.28, 1.75, "서버 강제 종료 시험", ["끈 동안 현장에 보관 → 켜면 자동 전송"], size=14)
rect(s, 8.45, 5.45, 4.28, 1.1, fill=NAVY)
text(s, 8.6, 5.52, 4.0, 0.95, [("유실 0건 · 중복 0건", {"size": 24, "bold": True, "color": WHITE}),
                               ("12/20 시뮬레이션 공정에서 시험", {"size": 11, "color": LINE})])

# ───────────────────────── 11. AI ③ 진단 에이전트 ─────────────────────────
s = new("AI ② 진단 에이전트: 읽기만 하고, 제어하지 않는다", JH, 45,
        "이 로그를 읽는 AI 에이전트를 붙였습니다. 원칙은 읽기만 한다는 것입니다. 조회 도구만 주고 로봇 제어에는 관여하지 않습니다. "
        "오류가 나면 직전 이벤트와 과거 사례를 모아 원인, 영향, 조치 세 줄로 알려 줍니다. "
        "프롬프트에는 주어진 사실만 쓰고 숫자를 지어내지 말라고 적었습니다. "
        "모델은 응답 시간과 정확도를 재서 골랐고, 5초 안에 답이 없으면 규칙 기반 요약으로 바로 넘어갑니다. "
        "시뮬레이션에서 다섯 가지 오류를 일부러 내서 모두 진단하는 것을 확인했습니다.",
        sub="오류가 나면 원인 · 영향 · 조치 3줄. 자연어로 로그 조회, 전후 비교 리포트")
picture(s, CAP / "prompt_agent_diagnose.png", 0.6, 1.65, w=7.6)
text(s, 0.6, 4.02, 7.6, 0.4, "진단 프롬프트: 주어진 사실만 근거 · 수치와 원인 창작 금지 · 제어 명령 금지",
     size=12, color=GRAY)
picture(s, CAP / "code_agent_tools.png", 0.6, 4.5, w=7.6)
text(s, 0.6, 6.7, 7.6, 0.35, "조회 전용 도구 정의 예: 전후 지표 비교", size=12, color=GRAY)
card(s, 8.45, 1.65, 4.28, 1.6, "제어 개입 0%", ["조회 도구만 제공", "로봇 명령 · 판정에는 관여 안 함"], size=14)
card(s, 8.45, 3.4, 4.28, 1.6, "모델을 재서 고름", ["즉시 진단: gemini-2.5-flash-lite", "평균 1.6초 · 평가 95.9점"], size=14)
card(s, 8.45, 5.15, 4.28, 1.6, "5초 안에 답이 없으면", ["규칙 기반 요약으로 전환", "오류 5종 진단 확인(시뮬레이션)"], size=14)

# ───────────────────────── 12. 디지털 트윈 영상 ─────────────────────────
s = new("디지털 트윈: 실물 신호로 움직이는 화면", JH, 40,
        "임나경 님이 만든 디지털 트윈입니다. 여덟 배속 영상입니다. 실물 로봇이 움직이는 동안 SO-101 관절 값, 컨베이어 상태, 검사 결과, "
        "두봇, 터틀봇, 다섯 가지 신호를 노트북으로 받아 Gazebo 화면의 로봇을 똑같이 움직입니다. "
        "표시 전용이라 실물에는 명령을 보내지 않습니다. 현장에 없는 포장과 출하 라인은 RoboDK로 만들어, "
        "터틀봇이 출발하면 가상 라인이 이어받도록 했습니다. 터틀봇이 다시 도킹할 때 화면이 32센티미터 튀는 문제도 "
        "기록을 분석해 고쳤습니다.",
        video="편집본/디지털트윈_최종공정_8배속_33초.mp4")
video_box(s, 0.6, 1.3, 8.6, 4.84, "디지털트윈_최종공정_8배속_33초.mp4", 33)
card(s, 9.5, 1.3, 3.23, 1.75, "받는 신호 5종", ["SO-101 · 컨베이어 · 검사", "Dobot · TurtleBot3 (UDP)"], size=13)
card(s, 9.5, 3.2, 3.23, 1.4, "표시 전용", ["실물에 명령을 보내지 않음"], size=13)
card(s, 9.5, 4.75, 3.23, 1.4, "RoboDK 출하 라인", ["포장 · 출하를 가상으로"], size=13)
text(s, 0.6, 6.2, 12.1, 0.6, "12/23 09:30 실물 공정 신호로 구동. 재도킹 때 화면이 튀는 거리 31.8 cm → 0.0 cm (같은 기록으로 재계산, 실물 재확인은 못 함)",
     size=12, color=GRAY)

# ───────────────────────── 14. 달라진 점과 한계 ─────────────────────────
s = new("계획과 달라진 점, 남은 일", JH, 35,
        "계획과 달라진 점도 말씀드립니다. 첫째, 최종 실물 실행은 설계한 ROS 2 상태 머신 대신, 각 장비를 순서대로 부르는 통합 스크립트로 지휘했습니다. "
        "상태 머신은 시뮬레이션에서, 검사 호출은 실물에서 따로 확인했습니다. 둘째, 트레이 안착 오차는 매번 카메라로 재지 못하고 한 번 잰 값을 기록했습니다. "
        "셋째, 강화학습 집기는 시뮬레이션에서 30번 중 25번까지 확인했고, 실물 적용은 다음 과제입니다.")
rows = [("실물 전체 지휘", "ROS 2 중앙 상태 머신", "장비를 차례로 부르는 통합 스크립트. 상태 머신은 시뮬레이션, 검사 호출은 실물에서 확인"),
        ("트레이 안착 오차", "카메라로 매번 측정", "한 번 잰 1.2 mm를 기록. 탑뷰 검수기는 사진 36칸 분류까지 확인"),
        ("학습 기반 집기", "실물 비교 실험", "시뮬레이션: 계산 20 · 모방 24 · 강화 25 (30회 중). 실물 미적용")]
text(s, 0.6, 1.35, 3.0, 0.4, "항목", size=13, bold=True, color=GRAY)
text(s, 3.7, 1.35, 3.0, 0.4, "계획", size=13, bold=True, color=GRAY)
text(s, 6.9, 1.35, 5.8, 0.4, "실제", size=13, bold=True, color=GRAY)
for i, (a, b, c) in enumerate(rows):
    y = 1.8 + i * 1.5
    rect(s, 0.6, y, 12.13, 1.35, fill=LIGHT)
    text(s, 0.75, y + 0.22, 2.9, 0.9, a, size=16, bold=True, color=TEAL, anchor=MSO_ANCHOR.MIDDLE)
    text(s, 3.7, y + 0.22, 3.0, 0.9, b, size=15, color=GRAY, anchor=MSO_ANCHOR.MIDDLE)
    text(s, 6.9, y + 0.22, 5.7, 0.9, c, size=15, color=NAVY, anchor=MSO_ANCHOR.MIDDLE)
text(s, 0.6, 6.65, 12.1, 0.4, "다음: 실물에서 ROS 2 상태 머신으로 전체 지휘 · 안착 오차 실측 · 물리 비상정지 · 컨베이어 정속 이송",
     size=13, bold=True, color=ORANGE)

# ───────────────────────── 15. 마무리 ─────────────────────────
s = new("정리", JH, 15,
        "정리하면, 제공받은 다섯 장비를 하나의 공정으로 잇고, AI 판정이 로봇 동작으로 이어지게 했으며, "
        "그 결과를 로그 숫자로 남겼습니다. 감사합니다.")
fin = [("장비 5종 통합", "컨베이어 → 검사 → 적재 → 상차 → 이송 → 반납\n한 배치 252초, 오류 없음"),
       ("AI 판정 → 로봇 동작", "치수 40/40 · 처음 보는 불량 15/16\n불량 3종을 불량 구역으로 분리"),
       ("숫자로 증명", "도킹 12.53 mm 실패 → 1.02 mm\n검사 906 ms → 107 ms")]
for i, (h, b) in enumerate(fin):
    rect(s, 0.6 + i * 4.11, 1.7, 3.9, 3.2, fill=LIGHT)
    text(s, 0.8 + i * 4.11, 1.9, 3.5, 0.6, h, size=22, bold=True, color=TEAL)
    text(s, 0.8 + i * 4.11, 2.7, 3.5, 2.0, b, size=16, color=NAVY, spacing=1.3)
text(s, 0.6, 5.5, 12.13, 0.8, "감사합니다", size=32, bold=True, align=PP_ALIGN.CENTER)

N_MAIN = len(prs.slides)

# ───────────────────────── 부록 ─────────────────────────
s = new("부록 A · AI 구현 코드: 검사 모델 학습", "", 0, "질문 대비용. 발표 중에는 넘기지 않는다.", appendix=True)
picture(s, CAP / "code_vision_training.png", 0.6, 1.3, w=10.6)
text(s, 0.6, 6.85, 12, 0.3, "bearing_logistics/scripts/so101_staging (강주호)", size=11, color=GRAY)

s = new("부록 B · 생성형 AI 프롬프트: 자연어 조회 · 상태 브리핑", "", 0, "질문 대비용.", appendix=True)
picture(s, CAP / "prompt_agent_query.png", 0.6, 1.3, w=9.4)
picture(s, CAP / "prompt_agent_health.png", 0.6, 4.1, w=9.4)

s = new("부록 C · 생성형 AI 프롬프트: 전후 비교 리포트", "", 0, "질문 대비용.", appendix=True)
picture(s, CAP / "prompt_agent_report.png", 0.6, 1.3, w=10.6)
text(s, 0.6, 4.75, 12.1, 1.8,
     ["모델 선정: 즉시 진단은 gemini-2.5-flash-lite(평균 1,620.8 ms, 95.9점)",
      "자연어 조회 · 리포트는 gemini-2.5-flash에서 gemini-3.1-flash-lite로 재선정(최대 2,965 ms, 96.6점)",
      "근거: docs/07_LLM모델선정_및_AI활용기록.md"], size=14)

s = new("부록 D · 학습 기반 집기 (시뮬레이션)", "", 0, "질문 대비용. 실물 미적용임을 먼저 말한다.", appendix=True)
picture(s, CAP / "result_pick_learning.png", 0.6, 1.3, w=9.2)
picture(s, CAP / "code_pick_ppo.png", 0.6, 5.0, w=6.2)
text(s, 7.0, 5.0, 5.7, 1.8,
     ["30회 중 성공: 계산식 20 · 모방학습 24 · 모방+강화학습 25", "Isaac Lab 시뮬레이션 결과 · 실물 미적용"],
     size=14)

s = new("부록 E · 실물 측정값 모음", "", 0, "질문 대비용.", appendix=True)
tbl = [("SO-101 12칸 집기 · 적재 (12/22)", "12/12 성공, 관절 값으로 계산한 오차 0.35 ~ 2.76 mm"),
       ("컨베이어 정지 위치", "카메라를 보며 2~3회 나눠 이동, 남은 거리 1 mm 이내"),
       ("Dobot 상차 · 반납", "각 약 16.4초"),
       ("도킹 단독 5회 (12/21 · 12/22)", "평균 1.02 mm · 재부팅 후 1.64 mm, 5/5 성공"),
       ("통합 주행 도킹 (12/22 ~ 23)", "3.05 · 3.15 · 1.49 · 2.24 mm"),
       ("최종 완주 (12/23 09:51)", "CYCLE 68.9초 · BATCH 252.3초 · 오류 코드 NONE"),
       ("불량 분리 (12/23 10:08 ~ 10:13)", "608: 22.19 mm · 606: 17.25 mm · 607 표면: 확률 1.00"),
       ("검사 응답 (12/22)", "젯슨 단독 추론 17 ms · ROS 2 호출 전체 107 ms")]
for i, (k, v) in enumerate(tbl):
    y = 1.3 + i * 0.66
    rect(s, 0.6, y, 12.13, 0.58, fill=LIGHT)
    text(s, 0.75, y + 0.08, 4.6, 0.45, k, size=14, bold=True, color=TEAL)
    text(s, 5.4, y + 0.08, 7.2, 0.45, v, size=14)
text(s, 0.6, 6.75, 12, 0.3, "근거: logs/exp/ · docs/logs/EXPERIMENT_WORKLOG.md", size=11, color=GRAY)

prs.save(HERE / "발표_v6.pptx")

# ───────────────────────── 대본 파일 ─────────────────────────
RATE = 5.2  # 초당 글자 수(공백 제외) 가정


def spoken(t):
    return sum(1 for c in t if not c.isspace())


total = sum(x[3] for x in SCRIPT)
out = ["# 발표 대본 v6", "",
       f"본문 {N_MAIN}장, 배정 {total}초({total // 60}분 {total % 60}초). 제한 10분. 부록 5장은 질문용이다.",
       f"읽는 시간은 초당 {RATE}자로 어림한 값이다. 실제로 소리 내어 재야 한다.", "",
       "| # | 슬라이드 | 발표 | 배정(초) | 읽기 추정(초) | 영상 |", "| ---: | :--- | :--- | ---: | ---: | :--- |"]
for n, title, who, sec, sc, vid in SCRIPT:
    out.append(f"| {n} | {title} | {who} | {sec} | {spoken(sc) / RATE:.0f} | {vid or ''} |")
out += ["", "## 대본", ""]
for n, title, who, sec, sc, vid in SCRIPT:
    out += [f"### {n}. {title} ({who} · {sec}초)", ""]
    if vid:
        out += [f"영상: `{vid}` — 영상이 도는 동안 말한다.", ""]
    out += [sc, ""]
(HERE / "발표_대본_v6.md").write_text("\n".join(out) + "\n" + (HERE / "_qa.md").read_text(encoding="utf-8"),
                                    encoding="utf-8", newline="\n")
print("slides", len(prs.slides), "main", N_MAIN, "seconds", total)
for n, title, who, sec, sc, vid in SCRIPT:
    est = spoken(sc) / RATE
    print(f"{n:>2} {who} {sec:>3}s est {est:5.1f}s {'OVER' if est > sec else ''}  {title}")
