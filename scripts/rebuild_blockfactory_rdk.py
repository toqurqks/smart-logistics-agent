#!/usr/bin/env python3
"""
현실 작업장 사진 기준으로 `BlockFactory.rdk` 맵을 재빌드하는 스크립트.

추가/개선된 현실 요소:
  - 기존 씬 이름/오브젝트 계층(`01   |   Workcell`, `02   |   Conveyor`, `03   |   Vision`,
    `04   |   Waffle`, `05   |   Dobot Magician`, `06   |   SO-ARM follower`,
    `RED 01`, `BLUE 01`, `Dobot/Follower turret|upper|forearm|tool`) 100% 유지
  - 확장 바닥 (`center=(-260, -90, -118), size=(2000, 1850, 12)`)
  - 좌측 블랙 케이스 장애물: `case(-485, -20, -16, 450, 360)` (`X in [-710, -260], Y in [-200, +160]`)
  - 좌측 케이스 위 D435i 스탠드 + 빨강/파랑 지지 블록 (`x=-420, y=-100`)
  - Dobot 에어 펌프 박스 (`(-205, -505, -16)`, `95x95x40 mm`)
  - SO-ARM 목재 분류 보드 (`(45, 215, 0)`, `185x185x8 mm`) + 상단 장식 블록
  - 바닥 `ㄷ`자 주행 차선 및 방향 화살표:
      `START(-452,-405) -> OUTER_BOTTOM(-920,-405) -> OUTER_TOP(-920,482) -> DOCK(-190,482)`

실행 예시:
  python3 scripts/rebuild_blockfactory_rdk.py
"""

from __future__ import annotations

import shutil
import socket
import sys
from collections import defaultdict
from math import atan2, cos, pi, sin
from pathlib import Path

import numpy as np

# RoboDK Python API 경로 자동 탐색
ROBODK_PY = Path("/RoboDK/Python")
if ROBODK_PY.exists() and str(ROBODK_PY) not in sys.path:
    sys.path.insert(0, str(ROBODK_PY))

# 프로젝트 모듈 임포트
REPO_ROOT = Path(__file__).resolve().parent.parent
ORCH_ROOT = REPO_ROOT / "logistics_orchestrator"
if str(ORCH_ROOT) not in sys.path:
    sys.path.insert(0, str(ORCH_ROOT))

from core.robodk_twin import (  # noqa: E402
    ARM_SPECS,
    BLOCK_SLOTS,
    CART_FRAME_NAME,
    DOCK_POS,
    HOME_POSES,
    OUTER_BOTTOM_POS,
    OUTER_TOP_POS,
    START_POS,
    WORLD_FRAME_NAME,
    compute_arm_poses,
)

BLOCK_FACTORY_DIR = Path("/home/ssafy/Downloads/BlockFactory")
STATION_PATH = BLOCK_FACTORY_DIR / "BlockFactory.rdk"
BACKUP_PATH = BLOCK_FACTORY_DIR / "BlockFactory.rdk.orig.bak"
CANDIDATE_PORTS = (20501, 20500, 20576)


def find_open_port(host: str = "127.0.0.1") -> int:
    for port in CANDIDATE_PORTS:
        sock = socket.socket(socket.AF_INET, socket.SOCK_STREAM)
        sock.settimeout(0.3)
        try:
            sock.connect((host, port))
            return port
        except OSError:
            continue
        finally:
            try:
                sock.close()
            except Exception:
                pass
    raise RuntimeError(
        f"실행 중인 RoboDK API 포트({host}:{list(CANDIDATE_PORTS)})를 찾지 못했습니다. "
        "RoboDK GUI를 먼저 실행한 뒤 다시 시도하세요."
    )


def backup_original_rdk() -> None:
    if STATION_PATH.exists() and not BACKUP_PATH.exists():
        shutil.copy2(STATION_PATH, BACKUP_PATH)
        print(f"[Backup] 원본 백업 완료: {BACKUP_PATH}")
    elif BACKUP_PATH.exists():
        print(f"[Backup] 기존 백업 유지: {BACKUP_PATH}")


def rebuild_station(port: int) -> None:
    from robodk.robolink import Robolink
    from robodk.robomath import Mat, rotx, roty, rotz, transl

    r = Robolink(robodk_ip="127.0.0.1", port=port, args="-NOUI")
    r.Command("API_NODELAY", "1")

    # 기존 동일 이름 스테이션이 열려 있으면 닫고 새로 빌드
    for st_item in list(r.ItemList(1)):  # ITEM_TYPE_STATION == 1
        if st_item.Name() == "BlockFactory":
            try:
                st_item.Delete()
            except Exception:
                pass

    s = r.AddStation("BlockFactory")
    r.Render(False)

    K = "1b2029"  # black/dark metal
    D = "303742"  # dark case
    M = "89949f"  # aluminum trim
    S = "c1ccd4"  # silver
    W = "f2f1e9"  # white
    R = "ef3031"  # red
    B = "126bff"  # blue
    G = "007954"  # green PCB
    Y = "ffbc12"  # yellow mark
    T = "14171c"  # dark tire/lens
    WOOD = "c8ad7f"  # wooden sorting board
    PURPLE = "7a3eb1"  # purple demo block

    mesh: dict[str, list[tuple[float, float, float]]] = defaultdict(list)

    def quad(c, a, b, d, e):
        mesh[c].extend([a, b, d, a, d, e])

    def tri(c, a, b, d):
        mesh[c].extend([a, b, d])

    def box(c, x, y, z, a, b, h):
        v = [
            (x + i * a / 2, y + j * b / 2, z + k * h / 2)
            for k in (-1, 1)
            for i, j in ((-1, -1), (1, -1), (1, 1), (-1, 1))
        ]
        for q in [(3, 2, 1, 0), (4, 5, 6, 7)] + [(i, (i + 1) % 4, (i + 1) % 4 + 4, i + 4) for i in range(4)]:
            quad(c, *[v[i] for i in q])

    def cyl(c, x, y, z, rad, h, axis=2):
        def pt(i, k):
            u = 2 * pi * i / 24
            a, b, d = rad * cos(u), rad * sin(u), k * h / 2
            off = [(d, a, b), (b, d, a), (a, b, d)][axis]
            return (x + off[0], y + off[1], z + off[2])

        for i in range(24):
            a, b, d, e = pt(i, -1), pt(i + 1, -1), pt(i + 1, 1), pt(i, 1)
            quad(c, a, b, d, e)
            if 0 < i < 23:
                mesh[c].extend([pt(0, -1), b, a, pt(0, 1), e, d])

    def part(name, parent=None, p=None):
        shapes = []
        for color, pts in mesh.items():
            shapes.extend([Mat(np.array(pts).T.tolist()), [i / 255 for i in bytes.fromhex(color)] + [1.0]])
        o = r.AddShape(shapes)
        mesh.clear()
        o.setName(name)
        o.setParent(parent or s)
        o.setPose(p if p is not None else transl(0, 0, 0))
        o.setVisible(True, False)
        return o

    def group(name, x=0.0, y=0.0, z=0.0):
        f = r.AddFrame(name, s)
        f.setPose(transl(x, y, z))
        f.setVisible(False)
        return f

    def tray(x, y, z, n, m, step):
        for i in range(n + 1):
            box(K, x + (i - n / 2) * step, y, z + 3, 5, m * step + 5, 6)
        for i in range(m + 1):
            box(K, x, y + (i - m / 2) * step, z + 3, n * step, 5, 6)

    def case(x, y, z, w, h):
        box(D, x, y, z - 48, w, h, 96)
        for sign in (-1, 1):
            for level in (z - 90, z - 5):
                box(S, x + sign * (w / 2 - 6), y, level, 12, h, 13)
                box(S, x, y + sign * (h / 2 - 6), level, w, 12, 13)
            for side in (-1, 1):
                box(M, x + sign * (w / 2 - 8), y + side * (h / 2 - 8), z - 48, 17, 17, 98)
        box(K, x, y - h / 2 - 8, z - 48, 100, 17, 15)

    base = group(WORLD_FRAME_NAME)

    # 1. 확장 바닥 & 3개의 플라이트 케이스 (중앙 / 하단 / 좌측 장애물 케이스)
    box("a3a6aa", -260, -90, -118, 2000, 1850, 12)
    case(0, 0, -16, 500, 640)        # 중앙 작업 테이블
    case(25, -540, -16, 550, 440)    # 하단 Dobot 케이스
    case(-485, -20, -16, 450, 360)   # 좌측 블랙 케이스 (장애물: X in [-710, -260], Y in [-200, +160])

    # 2. 바닥 `ㄷ`자 Waffle 주행 레인 & 방향 화살표
    #    START(-452,-405) -> OUTER_BOTTOM(-920,-405) -> OUTER_TOP(-920,482) -> DOCK(-190,482)
    # 2-a. 하단 가로 구간 (START -> OUTER_BOTTOM)
    for x in range(-920, -450, 62):
        for edge_y in (START_POS[1] - 180, START_POS[1] + 180):
            box(W, x, edge_y, -111, 32, 5, 1)
    for x in (-620, -780):
        box(W, x, START_POS[1], -111, 62, 9, 1)
        tri(W, (x - 27, START_POS[1] - 25, -110), (x - 27, START_POS[1] + 25, -110), (x - 62, START_POS[1], -110))

    # 2-b. 좌측 외곽 세로 구간 (OUTER_BOTTOM -> OUTER_TOP)
    for y in range(-405, 485, 62):
        for edge_x in (OUTER_BOTTOM_POS[0] - 180, OUTER_BOTTOM_POS[0] + 180):
            box(W, edge_x, y, -111, 5, 32, 1)
    for y in (-160, 80, 310):
        box(W, OUTER_BOTTOM_POS[0], y, -111, 9, 62, 1)
        tri(
            W,
            (OUTER_BOTTOM_POS[0] - 25, y + 27, -110),
            (OUTER_BOTTOM_POS[0] + 25, y + 27, -110),
            (OUTER_BOTTOM_POS[0], y + 62, -110),
        )

    # 2-c. 상단 가로 도킹 구간 (OUTER_TOP -> DOCK)
    for x in range(-920, -185, 62):
        for edge_y in (DOCK_POS[1] - 180, DOCK_POS[1] + 180):
            box(W, x, edge_y, -111, 32, 5, 1)
    for x in (-730, -520, -350):
        box(W, x, DOCK_POS[1], -111, 62, 9, 1)
        tri(W, (x + 27, DOCK_POS[1] - 25, -110), (x + 27, DOCK_POS[1] + 25, -110), (x + 62, DOCK_POS[1], -110))

    # START / DOCK 노란색 정차 박스
    for x, y, _z in (START_POS, DOCK_POS):
        for sign in (-1, 1):
            box(Y, x, y + sign * 159, -111, 340, 7, 1)
            for side in (-1, 1):
                box(Y, x + side * 167, y + sign * 135, -111, 6, 50, 1)

    part("Flight cases and floor", base)

    # 3. 중앙 20mm 모눈 작업판 & 예비 트레이
    box("dae2e7", 0, 0, -8, 500, 640, 16)
    for i in range(-12, 13):
        box(M, i * 20, 0, 0.12, 0.55, 610, 0.2)
    for i in range(-15, 16):
        box(M, 0, i * 20, 0.12, 485, 0.55, 0.2)
    for y in (-145, 10):
        box(D, 140, y, 0.6, 147, 125, 1)
    tray(0, -205, 0, 3, 3, 40)
    tray(0, 220, 0, 3, 1, 40)
    part("20 mm grid   |   spare trays", base)

    # 4. SO-ARM 옆 목재 분류 보드 & 장식 블록 (실제 사진 반영)
    box(WOOD, 45, 215, 4, 185, 185, 8)
    for bx, by, bc in (
        (10, 265, R),
        (5, 195, B),
        (65, 215, PURPLE),
        (75, 170, PURPLE),
        (78, 138, B),
    ):
        box(bc, bx, by, 23, 28, 28, 30)
    part("SO-ARM wooden sorting board", base)

    # 5. Dobot 에어 펌프 박스 (실제 사진: Dobot 좌측 후방)
    box(W, -205, -505, 4, 95, 95, 40)
    box(S, -205, -505, 24.5, 42, 42, 2)
    cyl(B, -238, -538, 25, 5, 3)
    part("Dobot air pump box", base)

    # 6. 컨베이어 벨트 + 모터
    belt = group("02   |   Conveyor", -120, -40, 0)
    box(K, 0, 0, 36, 102, 260, 36)
    for i in range(-12, 13):
        box(D, 0, i * 10, 54.1, 102, 0.65, 0.2)
    for j in (-1, 1):
        cyl(K, 0, j * 130, 36, 18, 102, 0)
        box(W, j * 61, 0, 32, 18, 274, 52)
        for k in (-1, 1):
            box(W, j * 61, k * 120, 15, 23, 45, 30)
            cyl(W, j * 61, k * 130, 36, 22, 18, 0)
            cyl(M, j * 61, k * 130, 36, 7, 20, 0)
    box(D, 91, 130, 36, 40, 41, 41)
    cyl(S, 113, 130, 36, 15, 6, 0)
    part("Belt + motor", belt)

    # 컨트롤러 보드
    box(G, 125, -100, 7, 62, 83, 9)
    for i in range(3):
        cyl([R, Y, Y][i], 142, -80 - i * 17, 16, 6, 10)
        box(S, 105 + 17 * i, -61, 15, 13, 12, 14)
    box(K, 114, -101, 15, 21, 27, 7)
    part("Controller", base)

    # 7. Vision: 좌측 블랙 케이스 위 D435i 스탠드 + 빨강/파랑 지지 블록
    vision = group("03   |   Vision")
    # 지지 블록 (실제 사진: 케이스 위 빨강/파랑 블록으로 삼각대 받침)
    box(R, -420, -155, 8, 160, 52, 48)
    box(B, -420, -45, 8, 160, 52, 48)
    box(B, -455, 25, 8, 140, 52, 48)

    vx, vy, vh = -420, -100, 410
    cyl(S, vx, vy, vh / 2 - 8, 9, vh + 16)
    box(K, vx, vy, 12, 110, 44, 16)
    box(K, vx, vy, 24, 36, 36, 24)
    # 상단 암 (START 바구니 상단까지 연장)
    box(S, (vx + START_POS[0]) / 2, vy, vh, abs(vx - START_POS[0]) + 15, 15, 14)
    box(K, START_POS[0], vy, vh, 30, 29, 25)
    part("D435i   |   left stand", vision)

    aim = transl(START_POS[0], vy, vh) * rotx(atan2(START_POS[1] - vy, vh - (START_POS[2] + 122)))
    box(S, 0, 0, -16, 90, 26, 21)
    box(T, 0, 0, -28, 86, 24, 3)
    for i in (-31, 0, 31):
        cyl("365180", i, 0, -31, 7, 5)
    part("D435i   |   RGB-D", vision, aim)

    optic = r.AddFrame("D435i   |   optical axis", vision)
    optic.setPose(aim * transl(0, 0, -36) * rotx(pi))
    optic.setVisible(False)

    # 우측 상단 보조 카메라 기둥
    cx, cy, ch = 236, 150, 485
    box(K, cx, cy, ch / 2, 22, 22, ch)
    box(K, cx, cy, 12, 36, 36, 24)
    box(K, cx - 22, cy, ch, 53, 16, 14)
    box(K, cx - 48, cy, ch, 26, 36, 21)
    box(T, cx - 48, cy, ch - 11, 24, 34, 3)
    cyl("365180", cx - 48, cy, ch - 14, 7, 6)
    part("Overhead camera   |   right post", vision)

    # 8. TurtleBot3 Waffle + 바구니 + 블록 (START_POS)
    aux = group(CART_FRAME_NAME, *START_POS)
    for z in (28, 56, 86):
        box(K, 0, 0, z, 286, 294, 10)
        for i in (-1, 1):
            for j in (-1, 1):
                cyl(D, i * 123, j * 125, z + 13, 8, 26)
    for i in (-1, 1):
        cyl(T, i * 143, 0, 34, 34, 21, 0)
        cyl(M, i * 143, 0, 34, 18, 23, 0)
    box(W, 0, 0, 104, 173, 235, 6)
    for i in (-1, 1):
        box(W, 85 * i, 0, 132, 5, 235, 50)
        box(W, 0, i * 115, 132, 170, 5, 50)
    part("TurtleBot3 Waffle + basket", aux)

    for name, slot in BLOCK_SLOTS.items():
        box(R if name.startswith("RED") else B, 0, 0, 15, 30, 30, 30)
        part(name, aux, transl(*slot))

    # 9. Dobot Magician (0) 및 SO-ARM Follower (1)
    for i, (x, y, z, h, a, b, tool) in enumerate(ARM_SPECS):
        prefix = ["Dobot", "Follower"][i]
        f = group(["05   |   Dobot Magician", "06   |   SO-ARM follower"][i], x, y, z)
        color = K if i == 1 else W
        alt = D if i == 1 else S
        poses = compute_arm_poses(i, HOME_POSES[i], transl_fn=transl, roty_fn=roty, rotz_fn=rotz)
        box(color, 0, 0, 7, 145 if not i else 80, 142 if not i else 82, 14)
        box(D, 0, 0, 15, 141 if not i else 79, 139 if not i else 81, 6)
        cyl(color, 0, 0, 26, 58 if not i else 35, 20)
        cyl(B, -31, -31, 20, 5, 4)
        part(prefix + " pedestal", f)

        cyl(alt, 0, 0, 40, 41 if not i else 30, 10)
        box(color, 0, 0, (43 + h) / 2, 51, 57, h - 43)
        cyl(T, 0, 0, h, 24, 76, 1)
        for j in (-1, 1):
            box(K, 0, j * 42, h, 32, 24, 32)
            cyl(M, 0, j * 55, h, 10, 3, 1)
        part(prefix + " turret", f, poses[0])

        for k, length in enumerate([a, b]):
            width = 21 if i else 26
            box(alt, length / 2, 0, 0, length, 24, 24)
            for side in (-1, 1):
                dy = side * width
                box(color, length / 2, dy, 0, length, 11, 32)
                for dx in (0, length):
                    cyl(color, dx, dy, 0, 16, 11, 1)
                    cyl(M, dx, dy + side * 6, 0, 8, 3, 1)
                    for dz in (-8, 8):
                        cyl(D, dx, dy + side * 6, dz, 2, 4, 1)
            if i == 0:
                box(W, length / 2, 0, 0, length - 35, 44, 35)
                box(K, length / 2, 0, 20, length - 37, 6, 5)
            else:
                box(T, length - 18, 0, 0, 43, 32, 37)
                cyl(R, length - 22, 0, 20, 2, 4)
            cyl(D, length, 0, 0, 15, 39, 1)
            part(prefix + [" upper", " forearm"][k], f, poses[k + 1])

        box(color, 0, 0, tool - 15, 33, 36, 32)
        if i == 0:
            cyl(D, 0, 0, 39, 14, 25)
            cyl(S, 0, 0, 21, 6, 22)
            cyl(T, 0, 0, 6, 12, 12)
        else:
            box(color, 0, 0, tool - 34, 32, 54, 18)
            for j in (-1, 1):
                box(color, 0, j * 22, (tool - 56) / 2, 18, 10, tool - 26)
                box(T, 0, j * 19, -6, 15, 6, 20)
        part(prefix + " tool", f, poses[3])

    r.Render(True)
    # `ㄷ`자 전체 경로가 한눈에 들어오는 시점
    r.setViewPose(transl(0, 0, -2850) * rotx(-0.56) * rotz(-0.20) * transl(260, 40, -40))
    r.CAMERA_AS_ITEM = True
    cam = r.Cam2D_Add(optic, "SIZE=480x360 SNAPSHOT=800x600 FOV=37 FAR_LENGTH=1600")
    cam.setName("D435i - Waffle RGB-D")
    r.Render(True)
    cam.setParam("Open", 0)

    r.Save(str(STATION_PATH), s)
    print(f"[Saved] {STATION_PATH} (children={len(s.Childs())}, port={port})")


def sync_cycle_py() -> None:
    """`/home/ssafy/Downloads/BlockFactory/source/cycle.py`의 경로도 `ㄷ`자로 동기화합니다."""
    cycle_path = BLOCK_FACTORY_DIR / "source" / "cycle.py"
    if not cycle_path.exists():
        return
    src = cycle_path.read_text(encoding="utf-8")
    old_block = """START=(-452,-405,-112)
TURN=(-452,482,-112)
DOCK=(-190,482,-112)
DOCK_POSE=transl(*DOCK)*rotz(-pi/2)
SLOTS={'RED 01':(53,-46,107),'BLUE 01':(53,46,107)}
CART='04   |   Waffle'
def steps(start,end,count):
    for j in range(1,count+1):
        f=.5-.5*cos(3.14159265*j/count)
        yield tuple(a+(b-a)*f for a,b in zip(start,end))

def route():
    for t in steps(START,TURN,40):
        yield transl(*t)
    for angle, in steps((0,),(-pi/2,),14):
        yield transl(*TURN)*rotz(angle)
    for t in steps(TURN,DOCK,18):
        yield transl(*t)*rotz(-pi/2)"""
    new_block = """START=(-452,-405,-112)
OUTER_BOTTOM=(-920,-405,-112)
OUTER_TOP=(-920,482,-112)
TURN=OUTER_TOP
DOCK=(-190,482,-112)
DOCK_POSE=transl(*DOCK)*rotz(-pi/2)
SLOTS={'RED 01':(53,-46,107),'BLUE 01':(53,46,107)}
CART='04   |   Waffle'
def steps(start,end,count):
    for j in range(1,count+1):
        f=.5-.5*cos(3.14159265*j/count)
        yield tuple(a+(b-a)*f for a,b in zip(start,end))

def route():
    # U-shaped path avoiding the left black flight case obstacle
    for angle, in steps((0,),(pi/2,),10):
        yield transl(*START)*rotz(angle)
    for t in steps(START,OUTER_BOTTOM,20):
        yield transl(*t)*rotz(pi/2)
    for angle, in steps((pi/2,),(0,),10):
        yield transl(*OUTER_BOTTOM)*rotz(angle)
    for t in steps(OUTER_BOTTOM,OUTER_TOP,36):
        yield transl(*t)
    for angle, in steps((0,),(-pi/2,),10):
        yield transl(*OUTER_TOP)*rotz(angle)
    for t in steps(OUTER_TOP,DOCK,26):
        yield transl(*t)*rotz(-pi/2)"""
    if old_block in src:
        cycle_path.write_text(src.replace(old_block, new_block), encoding="utf-8")
        print(f"[Synced] {cycle_path} -> U-shaped route")
    else:
        print(f"[Info] {cycle_path} 이미 갱신되었거나 패턴이 다릅니다.")


def main() -> None:
    port = find_open_port()
    backup_original_rdk()
    rebuild_station(port)
    sync_cycle_py()


if __name__ == "__main__":
    main()
