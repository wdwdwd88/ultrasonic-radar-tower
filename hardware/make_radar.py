"""
레이더 관제탑 3D 프린팅 부품 (Bambu Lab, ASA)
단위 mm, Z 위, -Y 가 앞(스캔 정면)

부품
  01_ebox_body      전장박스 몸통 (UNO 받침, 앞판 레일, 뒷면 포트 창)
  02_ebox_lid       전장박스 뚜껑 (탑 자리, 배선 구멍, 기상 관측함 자리)
  03_front_panel    앞 조작판 (다이얼, LED 3, 스위치 2) - 레일에 위에서 끼움
  04_tower          격자 철탑 (가운데 배선 관 ID 18)
  05_platform_skirt 전망대 아래 받침 (속 빈 배선실, 탑과 핀 결합)
  06_platform_deck  전망대 데크 (서보, 링 기둥, 경광등 마스트, 장애등, 조도센서, 난간)
  07_antenna_mount  레이더 안테나 (HC-SR04 거치대 + 격자 프레임, 서보 혼 결합)
  08_beacon_cap     경광등 회전 캡 (N20 D컷 3mm 축)
  09_weather_box    기상 관측함 (DHT22)
  핀 결합: 지름 2.0 구멍에 1.75mm 필라멘트 조각을 꽂는다
"""
import os
import numpy as np
import manifold3d as m3d
import trimesh

M = m3d.Manifold
OUT = os.path.join(os.path.dirname(os.path.abspath(__file__)), "stl")
os.makedirs(OUT, exist_ok=True)
SEG = 48
C22 = np.cos(np.radians(22.5))


# ---------------------------------------------------------------- 기본 도형
def box(x0, x1, y0, y1, z0, z1):
    return M.cube((x1 - x0, y1 - y0, z1 - z0)).translate((x0, y0, z0))


def cbox(cx, cy, sx, sy, z0, z1):
    return box(cx - sx / 2, cx + sx / 2, cy - sy / 2, cy + sy / 2, z0, z1)


def cyl(cx, cy, z0, z1, r, seg=SEG):
    return M.cylinder(z1 - z0, r, r, seg).translate((cx, cy, z0))


def cone(cx, cy, z0, z1, r0, r1, seg=SEG):
    return M.cylinder(z1 - z0, r0, r1, seg).translate((cx, cy, z0))


def cyl_y(cx, cz, y0, y1, r, seg=SEG):
    """Y 방향 원기둥 (벽 관통 구멍)"""
    return M.cylinder(y1 - y0, r, r, seg).rotate((-90, 0, 0)).translate((cx, y0, cz))


def octa(af, z0, z1, af_top=None):
    """맞변 거리 af 인 팔각기둥 (면이 X/Y 축에 평행)"""
    r0 = af / 2 / C22
    r1 = (af_top if af_top else af) / 2 / C22
    return M.cylinder(z1 - z0, r0, r1, 8).rotate((0, 0, 22.5)).translate((0, 0, z0))


def rod(p1, p2, r, seg=10):
    return M.batch_hull([M.sphere(r, seg).translate(tuple(p1)),
                         M.sphere(r, seg).translate(tuple(p2))])


def prism_xz(pts, y0, y1):
    """XZ 평면 볼록 다각형을 Y 방향으로 민 기둥"""
    p3 = [(x, y0, z) for x, z in pts] + [(x, y1, z) for x, z in pts]
    return M.hull_points(p3)


def union(parts):
    return M.batch_boolean(parts, m3d.OpType.Add)


def save(man, name):
    mesh = man.to_mesh()
    tm = trimesh.Trimesh(vertices=np.array(mesh.vert_properties)[:, :3],
                         faces=np.array(mesh.tri_verts), process=True)
    tm.export(os.path.join(OUT, name + ".stl"))
    return tm


CL = 0.3   # ASA 끼워맞춤 여유


def axis_pins(p):
    return [(p, 0), (-p, 0), (0, p), (0, -p)]

# ================================================================ 1. 전장박스 몸통
W, D = 200.0, 150.0          # 바깥
T = 1.6                      # 벽, 바닥 (가볍게: 0.4 노즐 4줄)
H = 46.0                     # 바닥 포함 높이 (안쪽 44.4: UNO 위 점퍼 꽂고도 여유)
WI, DI = W - 2 * T, D - 2 * T
YF = -D / 2 + T              # 앞벽 안쪽면 y
YB = D / 2 - T               # 뒷벽 안쪽면 y
PH = H - T - 0.3             # 조작판 높이 (윗끝이 뚜껑 바로 아래, 들뜸 방지)

# 앞 조작판
PW, PT = 136.0, 2.4                  # 판 폭, 두께
OPEN_W, OPEN_Z0 = 124.0, 10.0         # 앞벽 U자 홈 (위까지 터짐, 조작판이 막음)

# UNO R3 (보드 좌표: USB/전원잭 쪽 가장자리가 x_b=0)
UNO_HOLES = [(14.0, 2.5), (15.3, 50.7), (66.1, 7.6), (66.1, 35.5)]
UNO_L, UNO_W = 68.6, 53.3
UNO_GAP = 1.0                         # 뒷벽과 보드 가장자리 간격
UNO_X0 = -WI / 2 + 5.0                # 보드 y_b=0 이 놓이는 X
STANDOFF_H = 5.0


def uno_xy(xb, yb):
    return (UNO_X0 + yb, YB - UNO_GAP - xb)


def make_ebox_body():
    outer = box(-W / 2, W / 2, -D / 2, D / 2, 0, H)
    inner = box(-WI / 2, WI / 2, YF, YB, T, H + 1)
    body = outer - inner

    cuts = []
    # 앞벽 창
    cuts.append(box(-OPEN_W / 2, OPEN_W / 2, -D / 2 - 1, YF + 0.1, OPEN_Z0, H + 1))
    # 뒷벽 포트 창 (UNO USB-B + 전원잭 전체 범위)
    xa, _ = uno_xy(0, -1.5)
    xb_, _ = uno_xy(0, UNO_W + 1.5)
    pz0, pz1 = T + STANDOFF_H - 1.5, T + STANDOFF_H + 1.6 + 13.5
    ch = 9.0     # 45도 모서리 (윗변 브리지 줄임)
    cuts.append(prism_xz([(xa, pz0), (xb_, pz0), (xb_, pz1 - ch), (xb_ - ch, pz1), (xa + ch, pz1), (xa, pz1 - ch)],
                         YB - 0.1, D / 2 + 1))
    # 뒷벽 어댑터 선 구멍
    cuts.append(cyl_y(70, 16, YB - 0.1, D / 2 + 1, 6.0))
    # 좌우 통풍 슬롯
    def side_wall(side):
        a, b = side * (W / 2 + 1), side * (WI / 2 - 0.1)
        return min(a, b), max(a, b)

    for side in (-1, 1):
        xa_, xb2 = side_wall(side)
        for i in range(6):
            yc = -30 + i * 12
            cuts.append(box(xa_, xb2, yc - 1.5, yc + 1.5, 14, 40))
    # 뚜껑 여는 손가락 홈 (좌우 벽 위)
    for side in (-1, 1):
        xa_, xb2 = side_wall(side)
        cuts.append(box(xa_, xb2, -12, 12, H - 5, H + 1))
    body = body - union(cuts)

    adds = []
    # 조작판 레일 (판이 앞벽 안쪽면에 붙어서 위에서 아래로 미끄러져 들어감)
    rail_top = H
    for side in (-1, 1):
        x_in = side * (PW / 2 - 4)
        x_out = side * (PW / 2 + 3.5)
        blk = box(min(x_in, x_out), max(x_in, x_out), YF, YF + PT + CL + 2.2, T, rail_top)
        slot = box(min(side * (PW / 2 - 4.5), side * (PW / 2 + CL)), max(side * (PW / 2 - 4.5), side * (PW / 2 + CL)),
                   YF - 0.1, YF + PT + CL, T - 0.1, rail_top + 1)
        adds.append(blk - slot)
    # UNO 받침 기둥 + 위치 핀 (보드 구멍 3.2)
    for hb in UNO_HOLES:
        x, y = uno_xy(*hb)
        adds.append(cyl(x, y, T - 0.1, T + STANDOFF_H, 3.3))
        adds.append(cone(x, y, T + STANDOFF_H - 0.1, T + STANDOFF_H + 3.0, 1.35, 1.15, 24))
    # 브레드보드 자리 표시 (앞쪽 모서리 L 가이드, 830홀 165x55 기준)
    bb_y0 = YF + PT + CL + 9.0
    for side in (-1, 1):
        xe = side * (165 / 2 + 0.5)
        adds.append(box(min(xe, xe + side * 2), max(xe, xe + side * 2), bb_y0 - 2, bb_y0 + 12, T - 0.1, T + 1.5))
        adds.append(box(min(xe + side * 2, xe - side * 12), max(xe + side * 2, xe - side * 12), bb_y0 - 2, bb_y0, T - 0.1, T + 1.5))
    # 케이블 타이 고리 (바닥, 오른쪽 뒤 - 어댑터/릴레이 선 고정)
    for (cx, cy) in [(60, 40), (20, 40)]:
        loop = cbox(cx, cy, 10, 4, T - 0.1, T + 5) - cbox(cx, cy, 11, 2.0, T + 1.2, T + 3.6)
        adds.append(loop)
    return body + union(adds)


# ================================================================ 2. 뚜껑
LID_T = 1.6
LIP_D, LIP_T = 6.0, 1.6
TOWER_BASE = 74.0
TOWER_PIN = 25.0           # 탑 바닥판 핀: (±25,0),(0,±25) 다리 피해 축 위
PIN_R = 1.0                # 지름 2.0 (1.75 필라멘트)
WB_X, WB_Y = 72.0, -42.0   # 기상 관측함 위치 (뚜껑 위, 오른쪽 앞)
WB_PIN = 19.0              # 관측함 받침 핀 (벽 바깥)


def make_ebox_lid():
    """출력: 윗면을 베드에 대고 (립이 위로). 여기서는 사용 방향으로 모델링."""
    plate = box(-W / 2, W / 2, -D / 2, D / 2, 0, LID_T)
    lo = box(-WI / 2 + CL, WI / 2 - CL, YF + CL, YB - CL, -LIP_D, 0.1)
    li = box(-WI / 2 + CL + LIP_T, WI / 2 - CL - LIP_T, YF + CL + LIP_T, YB - CL - LIP_T, -LIP_D - 1, 0.2)
    lid = plate + (lo - li)
    cuts = []
    # 앞쪽 립은 조작판 자리만큼 없앰 (판 윗끝이 뚜껑 아래에 닿아 고정)
    cuts.append(box(-PW / 2 - 4.5, PW / 2 + 4.5, YF - 1, YF + CL + LIP_T + 3.0, -LIP_D - 1, 0.05))
    for (px, py) in axis_pins(TOWER_PIN):
        cuts.append(cyl(px, py, -LIP_D - 1, LID_T + 1, PIN_R, 16))
    # 배선 구멍 (탑 가운데 관 아래)
    cuts.append(cyl(0, 0, -LIP_D - 1, LID_T + 1, 11.0))
    # 기상 관측함: 핀 2개 + 선 구멍
    for dx in (-WB_PIN, WB_PIN):
        cuts.append(cyl(WB_X + dx, WB_Y, -LIP_D - 1, LID_T + 1, PIN_R, 16))
    cuts.append(cbox(WB_X, WB_Y, 13, 7, -LIP_D - 1, LID_T + 1))
    return lid - union(cuts)


# ================================================================ 3. 앞 조작판
# 판 좌표: x 좌우, z 바닥(T) 기준 높이, 판 바깥면 y=YF, 안쪽 y=YF+PT
POT = (-46.0, 26.0)
LEDS = [(-20.0, 30.0), (-8.0, 30.0), (4.0, 30.0)]
SWS = [(26.0, 26.0), (46.0, 26.0)]


def make_front_panel():
    """출력: 바깥면을 베드에 대고. 모델링은 바깥면 z=0, 안쪽으로 +z (평판 좌표)."""
    zb = T  # 판 아래 끝의 몸통 좌표 높이
    # 평판 좌표 (u, v) = (x, 몸통z - zb)
    plate = box(-PW / 2, PW / 2, 0, PH, 0, PT)
    cuts, adds = [], []
    pu, pv = POT[0], POT[1] - zb
    cuts.append(cyl(pu, pv, -1, PT + 1, 3.65))            # M7 나사 (WH148) / 6mm 축
    for (lu, lz) in LEDS:
        lv = lz - zb
        cuts.append(cyl(lu, lv, -1, PT + 7, 2.55))         # 5mm LED
        adds.append(cyl(lu, lv, PT - 0.1, PT + 6, 4.3))    # 안쪽 고정 칼라
    for (su, sz) in SWS:
        sv = sz - zb
        cuts.append(cyl(su, sv, -1, 1.4, 4.6))             # 바깥 오목홈 (지름 9.2, 깊이 1.4)
        cuts.append(cyl(su, sv, -1, PT + 1, 2.0))          # 플런저 구멍 4.0
        adds.append(cbox(su, sv, 6.3 + 2.4, 6.3 + 2.4, PT - 0.1, PT + 3.6) - cbox(su, sv, 6.3, 6.3, PT - 0.2, PT + 4))
    # 위쪽 손잡이 턱 (빼낼 때 잡는 곳)
    adds.append(box(-20, 20, PH - 2.0, PH, PT - 0.1, PT + 5))
    panel = (plate + union(adds)) - union(cuts)
    # 평판 좌표 -> 출력 좌표 (바깥면 베드) 는 그대로, 조립 미리보기용 변환은 별도
    return panel


def panel_to_body(man):
    """평판 좌표 -> 몸통 좌표"""
    # 평판: x=u, y=v(높이), z=두께(안쪽 +). 몸통: X=u, Z=zb+v, Y=YF+z
    return man.rotate((90, 0, 0)).translate((0, 0, 0)).mirror((0, 1, 0)).translate((0, YF, T))


# ================================================================ 4. 격자 철탑
TW_H = 120.0                  # 다리 높이
TB_S, TT_S = 74.0, 52.0       # 바닥판 / 윗판
PL_T = 3.0
TUBE_RI, TUBE_RO = 9.0, 11.5
TOP_PIN = 16.0                # 윗판 핀: (±16,0),(0,±16) 다리 피해 축 위
LEG_R, BR_R = 2.6, 1.7


def make_tower():
    """속 빈 사각 기둥 + 마름모 창 격자. 바닥판·발판 없음 (아래가 완전히 뚫림)."""
    z0, z1 = 0.0, TW_H
    wall = 1.6
    hb, ht = TB_S / 2 - 2, TT_S / 2          # 바닥 쪽 반폭 35, 위 26

    def half(z):
        return hb + (ht - hb) * (z - z0) / TW_H

    outer = M.hull_points([(sx * hb, sy * hb, z0) for sx in (-1, 1) for sy in (-1, 1)] +
                          [(sx * ht, sy * ht, z1) for sx in (-1, 1) for sy in (-1, 1)])
    inner = M.hull_points([(sx * (hb - wall), sy * (hb - wall), z0 - 1) for sx in (-1, 1) for sy in (-1, 1)] +
                          [(sx * (ht - wall), sy * (ht - wall), z1 + 1) for sx in (-1, 1) for sy in (-1, 1)])
    shell = outer - inner
    # 윗마개: 바깥은 사각, 안쪽은 45도 깔때기 (브리지 없음)
    cap_h = 14.0
    cap = M.hull_points([(sx * half(z1 - cap_h), sy * half(z1 - cap_h), z1 - cap_h) for sx in (-1, 1) for sy in (-1, 1)] +
                        [(sx * ht, sy * ht, z1 + PL_T) for sx in (-1, 1) for sy in (-1, 1)])
    r0 = half(z1 - cap_h) - wall               # 안쪽 내접원 반지름 (약 24.8)
    hgt = cap_h + PL_T
    funnel = cone(0, 0, z1 - cap_h - 0.01, z1 + PL_T + 0.01, r0, r0 - hgt, 48)   # 45도, 위 반지름 약 10.8
    cap = cap - funnel
    tower = shell + cap

    # 마름모 창 (면마다 같은 패턴, 다리 여백 5mm, 윗/아래 여백)
    hd, strut = 8.5, 2.6                     # 마름모 반대각선, 살 두께
    P = 2 * hd + strut * np.sqrt(2)          # 대각 격자 피치
    leg = 5.0
    zlo, zhi = z0 + 6, z1 - cap_h - 2
    holes = []
    j = 0
    zc = zlo + hd
    while zc + hd <= zhi:
        off = (P / 2) if j % 2 else 0.0
        hw = half(zc)
        k = -10
        while k <= 10:
            uc = k * P + off
            if abs(uc) - hd < hw - leg:      # 다리 여백 안쪽과 겹치는 것만
                d = M.hull_points([(uc - hd, 0, zc), (uc + hd, 0, zc), (uc, 0, zc - hd), (uc, 0, zc + hd),
                                   (uc - hd, 60, zc), (uc + hd, 60, zc), (uc, 60, zc - hd), (uc, 60, zc + hd)])
                holes.append(d)
            k += 1
        zc += P / 2
        j += 1
    face = union(holes)
    # 다리 여백으로 자름 (세로에 가까운 경사면이라 출력 문제 없음)
    clip = M.hull_points([(-(hb - leg), 0, zlo), (hb - leg, 0, zlo), (-(half(zhi) - leg), 0, zhi), (half(zhi) - leg, 0, zhi),
                          (-(hb - leg), 60, zlo), (hb - leg, 60, zlo), (-(half(zhi) - leg), 60, zhi), (half(zhi) - leg, 60, zhi)])
    face = face ^ clip
    windows = union([face.rotate((0, 0, a)) for a in (0, 90, 180, 270)])
    tower = tower - windows

    cuts = []
    for (px, py) in axis_pins(TOP_PIN):
        cuts.append(cyl(px, py, z1 - 4, z1 + PL_T + 1, PIN_R, 16))
    return tower - union(cuts)


# ================================================================ 5~6. 전망대
SK_H = 20.0
SK_AF0, SK_AF1 = 76.0, 110.0
SK_T = 2.0
DECK_T = 4.0
LIP_IN, LIP_OUT, LIP_H = 104.6, 107.6, 2.0   # 받침 벽(AF 104~110) 위에 얹힌 턱
DECK_AF = 114.0                               # 데크는 받침보다 2mm 넓게


def make_skirt():
    outer = octa(SK_AF0, 0, SK_H, SK_AF1)
    inner = octa(SK_AF0 - 2 * SK_T / C22 * 1.0, 2.5, SK_H + 0.01, SK_AF1 - 2 * SK_T)
    sk = outer - inner
    # 바닥판 가운데 배선 구멍 (탑 윗판 위)
    sk = sk - cyl(0, 0, -1, 4, 12.0)
    # 탑 윗판 핀 구멍
    for (px, py) in axis_pins(TOP_PIN):
        sk = sk - cyl(px, py, -1, 2.6, PIN_R, 16)
    # 위쪽 맞춤 턱 (데크 아래 홈에 들어감)
    lip = octa(LIP_OUT, SK_H - 0.1, SK_H + LIP_H) - octa(LIP_IN, SK_H - 1, SK_H + LIP_H + 1)
    return sk + lip


# SG90 (서보 축 = 데크 중심)
SV_L, SV_W = 22.8, 12.4        # 몸통
SV_OFF = 5.5                   # 축에서 몸통 중심까지 (+X)
SV_TAB_L, SV_TAB_HOLE = 32.4, 27.8
SV_TAB_T = 2.5                 # 날개 두께 (데크 위에 얹힘)
SV_ABOVE_TAB = 4.6             # 날개 윗면 ~ 몸통 윗면
SV_BOSS = 4.3                  # 몸통 윗면 ~ 기어 보스 윗면
RING_OD, RING_ID, RING_T = 44.5, 31.75, 3.2
# 높이 (데크 윗면 기준)
TAB_RECESS = 0.6               # 날개 자리 홈 깊이
Z_BODY_TOP = SV_TAB_T - TAB_RECESS + SV_ABOVE_TAB   # 6.5
RING_CX = 3.5                                 # 링 중심을 +X 로 3.5 옮김 -> 서보 몸통이 링 구멍 안에 들어감
Z_RING_BOT = SV_TAB_T - TAB_RECESS + 2.5      # 4.4 : 날개 + 나사머리 위
Z_HORN_BOT = Z_BODY_TOP + SV_BOSS + 0.5       # 11.9 (혼 아래면 추정)
MAST_POS = (-7.8, 44.3)        # 경광등 (반지름 45, 100도)
LED_POS = (31.8, 31.8)         # 장애등 (반지름 45, 45도)
CDS_POS = (-41.6, -24.0)       # 조도센서 (반지름 48, 210도)
N20_W, N20_D, N20_L = 12.0, 10.0, 24.5


def make_deck():
    """데크 윗면 z = DECK_T, 아랫면 z = 0. 출력: 그대로 (아랫면 베드)."""
    zt = DECK_T
    deck = octa(DECK_AF, 0, zt)
    # 아래 맞춤 홈
    groove = octa(LIP_OUT + 2 * CL, -1, LIP_H + 0.4) - octa(LIP_IN - 2 * CL, -2, LIP_H + 1)
    deck = deck - groove
    adds, cuts = [], []
    # 서보 몸통 구멍 + 나사 구멍
    cuts.append(cbox(SV_OFF, 0, SV_L + 0.6, SV_W + 0.6, -1, zt + 1))
    for dx in (-SV_TAB_HOLE / 2, SV_TAB_HOLE / 2):
        cuts.append(cyl(SV_OFF + dx, 0, -1, zt + 1, 0.9, 16))
    # 날개 자리 얕은 홈 (위치 잡기, 0.6)
    cuts.append(cbox(SV_OFF, 0, SV_TAB_L + 0.6, SV_W + 0.6, zt - TAB_RECESS, zt + 1))
    # 링 받침 기둥 4개 (45도 방향, 서보 날개/나사 피함) + 중심 맞춤 턱
    for ang in (45, 135, 225, 315):
        a = np.radians(ang)
        r = (RING_ID / 2 + RING_OD / 2) / 2           # 링 판 가운데
        x, y = RING_CX + r * np.cos(a), r * np.sin(a)
        adds.append(cyl(x, y, zt - 0.1, zt + Z_RING_BOT, 2.6, 24))
        ro = RING_OD / 2 + CL + 1.2
        xo, yo = RING_CX + ro * np.cos(a), ro * np.sin(a)
        adds.append(cyl(xo, yo, zt - 0.1, zt + Z_RING_BOT + 1.6, 1.2, 16))
        adds.append(rod((x, y, zt + 1), (xo, yo, zt + 1), 1.2))
    # 링/초음파 선 구멍 2개 (링 안쪽, 서보 몸통 옆)  A = +Y(뒤, 링), B = -Y(앞, 초음파)
    for sy in (-1, 1):
        cuts.append(cyl(-4.0, sy * 12.0, -1, zt + 1, 3.5))
    # 링 커넥터 슬롯: 링 판 바로 아래 (+Y 쪽). 링 패드/핀 헤더를 여기 위에 오게 돌려 놓으면
    #   점퍼 머리가 데크를 뚫고 배선실로 내려감
    cuts.append(cbox(RING_CX, (RING_ID / 2 + RING_OD / 2) / 2, 11.0, 6.0, -1, zt + 1))
    # 경광등 마스트 (N20 세워서, 기어박스 위)
    mx, my = MAST_POS
    sleeve_h = N20_L - zt + 1.2                       # 모터 윗면이 슬리브 윗면과 같게
    adds.append(cbox(mx, my, N20_W + 0.4 + 4, N20_D + 0.4 + 4, zt - 0.1, zt + sleeve_h))
    cuts.append(cbox(mx, my, N20_W + 0.4, N20_D + 0.4, 1.2, zt + sleeve_h + 1))
    # 바닥은 좌우 1.5mm 턱만 남기고 열어 둠 -> 모터 단자에 바로 점퍼 연결 가능
    cuts.append(cbox(mx, my, N20_W + 0.4 - 3.0, N20_D + 0.4, -1, 2))
    # 장애등 LED 기둥 (5mm LED)
    lx, ly = LED_POS
    adds.append(cyl(lx, ly, zt - 0.1, zt + 8, 5.0))
    cuts.append(cyl(lx, ly, -1, zt + 9, 2.6))
    # 조도센서 (머리 자리 + 다리 슬롯)
    cx_, cy_ = CDS_POS
    cuts.append(cyl(cx_, cy_, zt - 1.0, zt + 1, 2.95))
    cuts.append(cbox(cx_, cy_, 5.0, 1.8, -1, zt + 1))
    # 난간 대신 낮은 벽 (높이 7, 두께 1.6) + 세로 창 16개 - 가는 기둥 없이 빠르게 출력
    par = octa(DECK_AF, zt - 0.1, zt + 7) - octa(DECK_AF - 3.2, zt - 1, zt + 8)
    for k in range(16):
        a = np.radians(11.25 + k * 22.5)
        r = DECK_AF / 2 / C22
        par = par - cbox(0, 0, 4.0, 10, zt + 2.0, zt + 5.5).rotate((0, 0, np.degrees(a) - 90)).translate(
            (r * 0.96 * np.cos(a), r * 0.96 * np.sin(a), 0))
    par = par - cbox(mx, my, N20_W + 10, N20_D + 10, zt - 1, zt + 20)
    adds.append(par)
    return (deck + union(adds)) - union(cuts)


# ================================================================ 7. 안테나
# 로컬 좌표: 원점 = 서보 축, z=0 = 혼 아래면. 센서는 -Y 를 향함.
BASE_R, BASE_H = 15.0, 5.0
HORN_L, HORN_W, HORN_T, HORN_HUB = 35.5, 7.4, 2.0, 8.2
SR_W, SR_H, SR_T = 45.0, 20.0, 1.6
SR_Z0 = 25.0                  # 센서 기판 아래 끝 (핀 6 + 점퍼 머리 14 공간)
Y_BACK = -6.0                 # 뒤판 앞면 (드라이버 구멍 r3 과 떨어짐)
GAP_BACK = 3.0                # 기판 뒷면 부품 공간
Y_PCB_B = Y_BACK - GAP_BACK   # 기판 뒷면 y
Y_PCB_F = Y_PCB_B - SR_T - 0.4
FR_X = 30.0                   # 격자 프레임 기둥 x


def make_antenna():
    parts = []
    # 받침 원판 + 뒤판
    parts.append(cyl(0, 0, 0, BASE_H, BASE_R))
    parts.append(box(-SR_W / 2 - 2.3, SR_W / 2 + 2.3, Y_BACK - 0.1, Y_BACK + 2.4, 0, SR_Z0 + SR_H + 2))
    # 뒤판 -> 원판 보강 (뒤쪽)
    parts.append(box(-6, 6, Y_BACK, 8, 0, BASE_H + 3))
    # 옆벽 (기판 양 끝을 감싸는 슬롯)
    for s in (-1, 1):
        xw0, xw1 = s * (SR_W / 2 + CL), s * (SR_W / 2 + CL + 2.3)
        parts.append(box(min(xw0, xw1), max(xw0, xw1), Y_PCB_F - 1.6, Y_BACK, 0, SR_Z0 + SR_H + 2))
        # 뒷쪽 받침 리브 (기판 뒷면 지지, 가장자리 1.5mm)
        xr0, xr1 = s * (SR_W / 2 - 1.5), s * (SR_W / 2 + CL + 0.1)
        parts.append(box(min(xr0, xr1), max(xr0, xr1), Y_PCB_B, Y_BACK + 0.1, SR_Z0 - 2, SR_Z0 + SR_H + 2))
        # 앞쪽 턱 (기판 앞면 가장자리 1mm 덮음, 초음파 캔 지름 16 피함)
        xl0, xl1 = s * (SR_W / 2 - 1.0), s * (SR_W / 2 + CL + 0.1)
        parts.append(box(min(xl0, xl1), max(xl0, xl1), Y_PCB_F - 1.6, Y_PCB_F, SR_Z0 - 2, SR_Z0 + SR_H + 2))
    # 아래 받침 턱 (핀 자리 가운데 비움)
    ledge = box(-SR_W / 2 - CL, SR_W / 2 + CL, Y_PCB_F - 1.6, Y_BACK, SR_Z0 - 2, SR_Z0)
    ledge = ledge - box(-8, 8, Y_PCB_F - 2, Y_BACK + 1, SR_Z0 - 3, SR_Z0 + 1)
    parts.append(ledge)
    # 받침 턱 아래 지지 기둥 (출력 시 턱이 떠 있지 않게)
    for s in (-1, 1):
        parts.append(box(min(s * 12, s * (SR_W / 2 + CL)), max(s * 12, s * (SR_W / 2 + CL)),
                         Y_PCB_F - 1.6, Y_BACK, 0, SR_Z0 - 1.9))
    # 반사판 모양 뒤판 (오각형, 지붕 45도) - 격자 프레임 대신
    zr = SR_Z0 + SR_H + 2
    wr = SR_W / 2 + 2.3
    parts.append(prism_xz([(-wr, 0), (wr, 0), (wr, zr), (0, zr + wr), (-wr, zr)], Y_BACK - 0.1, Y_BACK + 2.4))
    ant = union(parts)
    cuts = []
    # 혼 홈 (아래면, 두 팔 혼 + 허브)
    cuts.append(cbox(0, 0, HORN_L, HORN_W, -1, HORN_T))
    cuts.append(cyl(0, 0, -1, HORN_T, HORN_HUB / 2))
    # 혼 나사 드라이버 구멍 (위에서 접근)
    cuts.append(cyl(0, 0, -1, 40, 3.0))
    # 센서 선 통로: 핀 아래 빈칸 + 원판/프레임 발을 뚫는 수직 구멍 (12 x 6.6)
    #   -> 선이 링 구멍 안으로 곧장 내려가 데크 구멍 B 로 들어감
    cuts.append(box(-7, 7, Y_PCB_F - 1.6, Y_BACK, BASE_H - 0.5, SR_Z0))
    cuts.append(box(-6, 6, Y_PCB_F - 1.6, Y_BACK, -1, BASE_H + 1))
    return ant - union(cuts)


# ================================================================ 8. 경광등 캡
def make_beacon():
    cap = cyl(0, 0, 0, 14, 7.0) + cone(0, 0, 14, 17, 7.0, 4.0)
    # 반사판 홈 (돌 때 잘 보이게)
    for a in (0, 180):
        cap = cap - box(-1.0, 1.0, 5.0, 8, 3, 20).rotate((0, 0, a))
    # D컷 축 구멍 (3mm, 평면 2.5)
    bore = cyl(0, 0, -1, 9, 1.65, 24) - box(-3, 3, 1.15, 3, -2, 10)
    return cap - bore


# ================================================================ 9. 기상 관측함
WB_IN_X, WB_IN_Y, WB_IN_Z = 28.0, 16.0, 44.0


def make_weather_box():
    wt = 2.0
    ox, oy = WB_IN_X + 2 * wt, WB_IN_Y + 2 * wt
    base = cbox(0, 0, ox + 10, oy + 6, 0, 2.0)
    shell = cbox(0, 0, ox, oy, 0, WB_IN_Z) - cbox(0, 0, WB_IN_X, WB_IN_Y, -1, WB_IN_Z - 0.01)
    # 45도 지붕
    roof = M.hull_points([(-ox / 2 - 1.5, -oy / 2 - 1.5, WB_IN_Z), (ox / 2 + 1.5, -oy / 2 - 1.5, WB_IN_Z),
                          (-ox / 2 - 1.5, oy / 2 + 1.5, WB_IN_Z), (ox / 2 + 1.5, oy / 2 + 1.5, WB_IN_Z),
                          (-ox / 2 - 1.5, 0, WB_IN_Z + oy / 2 + 1.5), (ox / 2 + 1.5, 0, WB_IN_Z + oy / 2 + 1.5),
                          (-ox / 2 - 1.5, -oy / 2 - 1.5, WB_IN_Z - 2), (ox / 2 + 1.5, -oy / 2 - 1.5, WB_IN_Z - 2),
                          (-ox / 2 - 1.5, oy / 2 + 1.5, WB_IN_Z - 2), (ox / 2 + 1.5, oy / 2 + 1.5, WB_IN_Z - 2)])
    wb = base + shell + roof
    cuts = []
    # 통풍 루버 슬롯 (네 면)
    for z in np.arange(8, WB_IN_Z - 4, 5.0):
        cuts.append(box(-ox / 2 + 4, ox / 2 - 4, -oy / 2 - 1, oy / 2 + 1, z, z + 2.2))
        cuts.append(box(-ox / 2 - 1, ox / 2 + 1, -oy / 2 + 4, oy / 2 - 4, z, z + 2.2))
    # 바닥 선/핀 구멍 (모듈은 아래에서 밀어 넣음)
    cuts.append(cbox(0, 0, WB_IN_X, WB_IN_Y, -1, 3))
    for dx in (-WB_PIN, WB_PIN):
        cuts.append(cyl(dx, 0, -1, 3, PIN_R, 16))
    return wb - union(cuts)


# ================================================================ 실행
if __name__ == "__main__":
    parts = {
        "01_tower": make_tower(),
        "02_platform_skirt": make_skirt(),
        "03_platform_deck": make_deck(),
        "04_antenna_mount": make_antenna(),
        "05_beacon_cap": make_beacon(),
    }
    for name, man in parts.items():
        if name == "02_ebox_lid":            # 출력 방향: 윗면을 베드에
            man = man.rotate((180, 0, 0))
        man = man.translate((0, 0, -man.bounding_box()[2]))   # 바닥 z=0
        tm = save(man, name)
        bb = tm.bounds
        print(f"{name:20s} watertight={tm.is_watertight} vol={tm.volume/1000:7.1f}cm3 "
              f"size={np.round(bb[1]-bb[0],1)} bodies={len(man.decompose())}")
