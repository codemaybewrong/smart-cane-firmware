# -*- coding: utf-8 -*-
"""
시각장애인용 스마트 보조 지팡이 - 3D 프린팅 부품 생성 스크립트 (Fusion 360 API)

실행: Fusion 360 > UTILITIES > ADD-INS > Scripts and Add-Ins > [+] > 이 폴더 선택 > Run
결과: 이 스크립트 폴더의 output/ 에 다음 파일이 저장된다.
  - SmartCane.f3d            (Fusion 360 아카이브, 전체 조립 상태)
  - SmartCane.step           (STEP, 다른 CAD 호환용)
  - 01_Box_Base.stl ...      (3D 프린팅용 부품별 STL)

좌표계(조립 기준): Z = 샤프트 축(위쪽 +), -Y = 진행 방향(앞), 단위 mm
치수는 아래 파라미터만 바꾸고 다시 실행하면 된다. "실측 필요" 표시 값은 반드시 캘리퍼스로 확인할 것.
"""
import adsk.core
import adsk.fusion
import traceback
import os
import math

# =====================================================================
# 1. 파라미터 (mm, deg)
# =====================================================================
# --- 지팡이 샤프트 (실측 필요) ---
SHAFT_D_UPPER = 22.0      # 상단 샤프트 외경 (손잡이·박스 클램프 위치)
SHAFT_D_LOWER = 16.0      # 하단 샤프트 외경 (바닥 센서 클램프 위치)
FIT = 0.2                 # 축 구멍 반경 여유

# --- 하드웨어 박스 외형 ---
BOX_W = 56.0              # 폭 (X)
BOX_D = 44.0              # 두께 (Y, 앞뒤)
BOX_H = 96.0              # 높이 (Z, 샤프트 방향)
BOX_R = 6.0               # 세로 모서리 라운드
WALL = 2.4                # 벽 두께 (0.4 노즐 6줄)
COVER_D = 20.0            # 앞 커버 깊이 (나머지는 베이스)

# --- 커버 결합 (M3 x 25 볼트 4개) ---
BOSS_R = 4.0
BOSS_HOLE_D = 2.6         # 셀프태핑 M3. 인서트 너트 사용 시 4.0
BOSS_HOLE_DEPTH = 14.0
SCREW_CLR_D = 3.4
CBORE_D = 6.2
CBORE_DEPTH = 3.2

# --- 방수 립 (IP54 보조, 실리콘 실런트 병행) ---
LIP_H = 2.5
LIP_T = 1.2
LIP_CLR = 0.25

# --- 배터리 (DTP634169: 69 x 41 x 6.3) ---
BAT_L = 69.0
BAT_W = 41.0
BAT_CLR = 0.5
BAT_BAY = 7.5             # 뒷벽 ~ 내부 플레이트 간격
RIB_T = 1.2
RIB_H = 4.0

# --- 내부 마운팅 플레이트 (Shield/PaHub/Grove 모듈을 케이블타이·M2/M3로 고정) ---
PLATE_T = 2.0
POST_R = 3.0
POST_X = 12.0
POST_Z = 7.0              # 위/아래 끝에서의 거리
POST_HOLE_DEPTH = 7.0
GRID_PITCH = 7.0
GRID_HOLE_D = 3.2

# --- 전방 ToF (M5Stack U172, 실측 필요) ---
TOF_UNIT_W = 32.0         # X
TOF_UNIT_H = 24.0         # Z
TOF_UNIT_T = 8.0
TOF_Z = 70.0              # 센서 면 중심 높이 (박스 바닥 기준)
TOF_TILT = 28.0           # 박스 정면 대비 하향 보정각. 파지각 55° 기준 빔이 수평보다 약 7° 위
TOF_WIN_W, TOF_WIN_H = 24.0, 18.0
GLASS_W, GLASS_H, GLASS_T = 30.0, 24.0, 1.0   # 아크릴 커버(1mm) 안쪽 접착 홈
BEZEL_W, BEZEL_H, BEZEL_P = 32.0, 26.0, 1.5   # 외부 돌출 베젤 (촉각 기준점)

# --- 부저 음향 홀 ---
BUZ_Z = 22.0
BUZ_HOLE_D = 1.8
BUZ_PITCH = 3.2
BUZ_RADIUS = 7.5

# --- 측면 택트 스위치 (12x12 기준, 실측 필요) ---
BTN_Y = -11.0
BTN_Z = 50.0
BTN_HOLE_D = 7.5
BTN_BODY = 12.6           # 스위치 몸체 + 여유
BTN_RING_OD, BTN_RING_ID, BTN_RING_H = 15.0, 11.0, 1.5

# --- 하단 포트 ---
USB_W, USB_D = 12.0, 6.5  # USB-C 개구부 (방수 캡은 TPU 별도)
USB_X, USB_Y = 0.0, 4.0
CABLE_HOLE_D = 7.0        # 바닥 센서 케이블 그로밋
CABLE_X, CABLE_Y = 18.0, 4.0
TOP_WIRE_D = 5.0          # 손잡이 진동모터 배선 구멍(상면)

# --- 탈부착 T-레일 (공구 없이 위로 들어 올려 분리, 3mm 핀으로 잠금) ---
MB_W = 28.0               # 마운트 블록 폭
MB_D = 8.0                # 마운트 블록 두께
MB_Z0, MB_Z1 = 18.0, BOX_H - 8.0
SLOT_Z0 = 28.0            # 슬롯 바닥(막힘). 위쪽은 열림
SLOT_NECK_D = 3.0
SLOT_HEAD_D = 3.2
RAIL_NECK_W = 8.0
RAIL_HEAD_W = 16.0
RAIL_CLR = 0.3
RAIL_L = 40.0
LOCK_PIN_D = 3.2

# --- 샤프트 클램프 공통 (M3 볼트 + 나비너트) ---
COLLAR_WALL = 3.8
EAR_W = 14.0
EAR_EXT = 9.0
SLIT = 2.0
BOLT_CLR_D = 3.4

# --- 바닥 센서 클램프 (M5Stack U010, 실측 필요) ---
U010_W, U010_H, U010_T = 32.0, 24.0, 8.0
FLOOR_TILT = 55.0         # 샤프트 수직면 대비 하향각 → 지면 약 22° 아래, 50cm 앞 조준
FC_LEN = 30.0
FC_GAP = 20.0
FW_X, FW_Z = 16.0, 10.0   # 센서 창

# --- T형 손잡이 (TPU 95A 또는 PETG) ---
HANDLE_WALL = 3.5
SOCKET_DEPTH = 44.0
GRIP_Z = 60.0
GRIP_R = 15.0
GRIP_BACK = 14.0
GRIP_FRONT = 92.0
MOTOR_D = 10.6            # 코인 진동모터 Ø10
MOTOR_DEPTH = 3.6
MOTOR_Y = 45.0
WIRE_D = 3.5

# --- 조립 배치 ---
BOX_ZB = -143.0           # 박스 바닥 Z (손잡이 아래 분리 여유 확보)
FLOOR_CLAMP_Z = -950.0

# =====================================================================
# 2. 형상 헬퍼 (TemporaryBRepManager, 내부 단위 cm)
# =====================================================================
MM = 0.1
TBM = None
LOG = []
UNION = adsk.fusion.BooleanTypes.UnionBooleanType
DIFF = adsk.fusion.BooleanTypes.DifferenceBooleanType
INTER = adsk.fusion.BooleanTypes.IntersectionBooleanType


def P(x, y, z):
    return adsk.core.Point3D.create(x * MM, y * MM, z * MM)


def V(x, y, z):
    return adsk.core.Vector3D.create(x, y, z)


def rbox(x0, x1, y0, y1, z0, z1):
    obb = adsk.core.OrientedBoundingBox3D.create(
        P((x0 + x1) / 2, (y0 + y1) / 2, (z0 + z1) / 2), V(1, 0, 0), V(0, 1, 0),
        abs(x1 - x0) * MM, abs(y1 - y0) * MM, abs(z1 - z0) * MM)
    return TBM.createBox(obb)


def cyl(p1, p2, r):
    return TBM.createCylinderOrCone(P(*p1), r * MM, P(*p2), r * MM)


def sphere(c, r):
    return TBM.createSphere(P(*c), r * MM)


def copy(b):
    return TBM.copy(b)


def _bool(a, b, t, tag):
    if not TBM.booleanOperation(a, b, t):
        LOG.append('boolean 실패: ' + tag)
    return a


def union(a, b, tag='union'):
    return _bool(a, b, UNION, tag)


def cut(a, b, tag='cut'):
    return _bool(a, b, DIFF, tag)


def intersect(a, b, tag='intersect'):
    return _bool(a, b, INTER, tag)


def move(b, dx, dy, dz):
    m = adsk.core.Matrix3D.create()
    m.translation = V(dx * MM, dy * MM, dz * MM)
    TBM.transform(b, m)
    return b


def rotx(b, deg):
    """원점 기준 X축 회전. +각도면 -Y(앞) 방향 면이 -Z(아래)로 기운다."""
    m = adsk.core.Matrix3D.create()
    m.setToRotation(math.radians(deg), V(1, 0, 0), P(0, 0, 0))
    TBM.transform(b, m)
    return b


def rrect_z(cx, cy, lx, ly, z0, z1, r):
    """Z방향 세로 모서리가 둥근 직육면체."""
    r = min(r, lx / 2 - 0.01, ly / 2 - 0.01)
    if r <= 0.05:
        return rbox(cx - lx / 2, cx + lx / 2, cy - ly / 2, cy + ly / 2, z0, z1)
    b = rbox(cx - lx / 2 + r, cx + lx / 2 - r, cy - ly / 2, cy + ly / 2, z0, z1)
    union(b, rbox(cx - lx / 2, cx + lx / 2, cy - ly / 2 + r, cy + ly / 2 - r, z0, z1))
    for sx in (-1, 1):
        for sy in (-1, 1):
            x = cx + sx * (lx / 2 - r)
            y = cy + sy * (ly / 2 - r)
            union(b, cyl((x, y, z0), (x, y, z1), r), 'rrect corner')
    return b


def ring_xz(cx, cz, ox, oz, ix, iz, y0, y1):
    """XZ 평면의 사각 링을 Y방향으로 y0~y1 만큼."""
    r = rbox(cx - ox / 2, cx + ox / 2, y0, y1, cz - oz / 2, cz + oz / 2)
    cut(r, rbox(cx - ix / 2, cx + ix / 2, y0 - 1, y1 + 1, cz - iz / 2, cz + iz / 2), 'ring')
    return r


def collar(r_in, r_out, z0, z1, bolt_zs):
    """샤프트 분할 클램프. 원점 축(Z), 슬릿·귀(ear)는 +Y 쪽."""
    c = cyl((0, 0, z0), (0, 0, z1), r_out)
    union(c, rbox(-EAR_W / 2, EAR_W / 2, r_in, r_out + EAR_EXT, z0, z1), 'collar ear')
    cut(c, cyl((0, 0, z0 - 1), (0, 0, z1 + 1), r_in), 'collar bore')
    cut(c, rbox(-SLIT / 2, SLIT / 2, 0, r_out + EAR_EXT + 1, z0 - 1, z1 + 1), 'collar slit')
    yb = r_out + EAR_EXT / 2
    for z in bolt_zs:
        cut(c, cyl((-EAR_W, yb, z), (EAR_W, yb, z), BOLT_CLR_D / 2), 'collar bolt')
    return c


# =====================================================================
# 3. 부품 형상 (박스 로컬 좌표: 박스 중심 X=0, Y=0, 바닥 Z=0)
# =====================================================================
def build_enclosure():
    W, D, H, R, T = BOX_W, BOX_D, BOX_H, BOX_R, WALL
    ys = -D / 2 + COVER_D          # 베이스/커버 분할면
    yb_in = D / 2 - T              # 뒷벽 내면
    yf_in = -D / 2 + T             # 앞벽 내면
    xi = W / 2 - T                 # 측벽 내면
    BIG = 1000.0

    outer = rrect_z(0, 0, W, D, 0, H, R)
    cav = rrect_z(0, 0, W - 2 * T, D - 2 * T, T, H - T, max(R - T, 0.5))

    base = copy(outer)
    intersect(base, rbox(-BIG, BIG, ys, BIG, -BIG, BIG), 'base split')
    cut(base, copy(cav), 'base cavity')
    cover = copy(outer)
    intersect(cover, rbox(-BIG, BIG, -BIG, ys, -BIG, BIG), 'cover split')
    cut(cover, copy(cav), 'cover cavity')

    # --- 나사 보스 ---
    sx = xi - 4.5
    szs = (T + 4.5, H - T - 4.5)
    screws = [(x, z) for x in (-sx, sx) for z in szs]
    for x, z in screws:
        union(base, cyl((x, ys, z), (x, yb_in + T / 2, z), BOSS_R), 'base boss')
        union(cover, cyl((x, -D / 2 + T / 2, z), (x, ys, z), BOSS_R), 'cover boss')

    # --- 방수 립 (베이스 → 커버 안쪽으로 끼움) ---
    lo_x = 2 * xi - 2 * LIP_CLR
    lo_z = (H - 2 * T) - 2 * LIP_CLR
    in_x, in_z = lo_x - 2 * LIP_T, lo_z - 2 * LIP_T
    lip = ring_xz(0, H / 2, lo_x, lo_z, in_x, in_z, ys - LIP_H, ys + 4)
    for x, z in screws:
        cut(lip, cyl((x, ys - LIP_H - 1, z), (x, ys, z), BOSS_R + 0.4), 'lip relief')
    union(base, lip, 'lip')
    union(base, ring_xz(0, H / 2, 2 * xi + 0.2, H - 2 * T + 0.2, in_x, in_z, ys, ys + 4), 'lip bridge')

    for x, z in screws:
        cut(base, cyl((x, ys - LIP_H - 1, z), (x, ys + BOSS_HOLE_DEPTH, z), BOSS_HOLE_D / 2), 'boss hole')
        cut(cover, cyl((x, -D / 2 - 1, z), (x, ys + 1, z), SCREW_CLR_D / 2), 'screw clr')
        cut(cover, cyl((x, -D / 2 - 1, z), (x, -D / 2 + CBORE_DEPTH, z), CBORE_D / 2), 'cbore')

    # --- 배터리 베이 리브 (뒷벽) ---
    bx, bz = BAT_W + 2 * BAT_CLR, BAT_L + 2 * BAT_CLR
    rib = ring_xz(0, H / 2, bx + 2 * RIB_T, bz + 2 * RIB_T, bx, bz, yb_in - RIB_H, yb_in + 0.5)
    cut(rib, rbox(-6, 6, yb_in - RIB_H - 1, yb_in + 1, H / 2 + bz / 2 - 1, H / 2 + bz / 2 + RIB_T + 1), 'rib wire gap')
    union(base, rib, 'battery rib')

    # --- 내부 플레이트 지지 포스트 ---
    plate_y1 = yb_in - BAT_BAY
    plate_y0 = plate_y1 - PLATE_T
    posts = [(x, z) for x in (-POST_X, POST_X) for z in (POST_Z, H - POST_Z)]
    for x, z in posts:
        union(base, cyl((x, plate_y1, z), (x, yb_in + T / 2, z), POST_R), 'post')
        cut(base, cyl((x, plate_y1 - 1, z), (x, plate_y1 + POST_HOLE_DEPTH, z), BOSS_HOLE_D / 2), 'post hole')

    # --- 뒷면 T-슬롯 마운트 블록 ---
    yb = D / 2
    y_back = yb + MB_D
    union(base, rbox(-MB_W / 2, MB_W / 2, yb - 0.5, y_back, MB_Z0, MB_Z1), 'mount block')
    neck_w = RAIL_NECK_W / 2 + RAIL_CLR
    head_w = RAIL_HEAD_W / 2 + RAIL_CLR
    y_neck0 = y_back - SLOT_NECK_D
    y_head0 = y_neck0 - SLOT_HEAD_D
    cut(base, rbox(-neck_w, neck_w, y_neck0, y_back + 1, SLOT_Z0, H + 5), 'slot neck')
    cut(base, rbox(-head_w, head_w, y_head0, y_neck0 + 0.01, SLOT_Z0, H + 5), 'slot head')
    pin_y = (y_head0 + y_neck0) / 2
    pin_z = SLOT_Z0 + RAIL_L / 2
    cut(base, cyl((-MB_W, pin_y, pin_z), (MB_W, pin_y, pin_z), LOCK_PIN_D / 2), 'lock pin')

    # --- 하단/상단 포트 ---
    cut(base, rbox(USB_X - USB_W / 2, USB_X + USB_W / 2, USB_Y - USB_D / 2, USB_Y + USB_D / 2, -1, T + 0.5), 'usb')
    cut(base, cyl((CABLE_X, CABLE_Y, -1), (CABLE_X, CABLE_Y, T + 0.5), CABLE_HOLE_D / 2), 'cable hole')
    cut(base, cyl((0, yb_in - RIB_H - 3, H - T - 0.5), (0, yb_in - RIB_H - 3, H + 1), TOP_WIRE_D / 2), 'top wire')

    # --- 커버: ToF 창, 아크릴 홈, 베젤 ---
    th = math.radians(TOF_TILT)
    half_h = (TOF_UNIT_H + 4.8) / 2
    yf = yf_in + half_h * math.sin(th) - 0.3      # 기울어진 프레임 윗변이 앞벽에 닿도록
    win_z = TOF_Z - (yf - (-D / 2)) * math.tan(th)  # 빔이 앞면을 지나는 높이
    union(cover, ring_xz(0, win_z, BEZEL_W, BEZEL_H, TOF_WIN_W, TOF_WIN_H, -D / 2 - BEZEL_P, -D / 2 + 0.5), 'bezel')
    cut(cover, rbox(-GLASS_W / 2, GLASS_W / 2, yf_in - GLASS_T, yf_in + 0.5,
                    win_z - GLASS_H / 2, win_z + GLASS_H / 2), 'glass recess')

    frame = ring_xz(0, 0, TOF_UNIT_W + 0.6 + 2 * 2.4, TOF_UNIT_H + 0.6 + 2 * 2.4,
                    TOF_UNIT_W + 0.6, TOF_UNIT_H + 0.6, 0, 4.0)
    rotx(frame, TOF_TILT)
    move(frame, 0, yf, TOF_Z)
    intersect(frame, rbox(-xi, xi, yf_in - 0.5, ys - 0.2, T, H - T), 'tof frame trim')
    union(cover, frame, 'tof frame')
    cut(cover, rbox(-TOF_WIN_W / 2, TOF_WIN_W / 2, -D / 2 - BEZEL_P - 1, yf_in + 0.6,
                    win_z - TOF_WIN_H / 2, win_z + TOF_WIN_H / 2), 'tof window')

    # --- 커버: 부저 홀 ---
    n = int(BUZ_RADIUS // BUZ_PITCH)
    for i in range(-n, n + 1):
        for j in range(-n, n + 1):
            x, z = i * BUZ_PITCH, BUZ_Z + j * BUZ_PITCH
            if math.hypot(i * BUZ_PITCH, j * BUZ_PITCH) <= BUZ_RADIUS:
                cut(cover, cyl((x, -D / 2 - 1, z), (x, yf_in + 1, z), BUZ_HOLE_D / 2), 'buzzer')

    # --- 커버: 측면(+X) 버튼, 촉각 링, 스위치 홀더 ---
    union(cover, cyl((W / 2 - 0.3, BTN_Y, BTN_Z), (W / 2 + BTN_RING_H, BTN_Y, BTN_Z), BTN_RING_OD / 2), 'btn ring')
    holder = rbox(xi - 4.0, xi + 0.3, BTN_Y - BTN_BODY / 2 - 2, BTN_Y + BTN_BODY / 2 + 2,
                  BTN_Z - BTN_BODY / 2 - 2, BTN_Z + BTN_BODY / 2 + 2)
    cut(holder, rbox(xi - 5, xi + 1, BTN_Y - BTN_BODY / 2, BTN_Y + BTN_BODY / 2,
                     BTN_Z - BTN_BODY / 2, BTN_Z + BTN_BODY / 2), 'btn holder')
    union(cover, holder, 'btn holder')
    cut(cover, cyl((xi - 1, BTN_Y, BTN_Z), (W / 2 + BTN_RING_H + 1, BTN_Y, BTN_Z), BTN_HOLE_D / 2), 'btn hole')
    cut(cover, cyl((W / 2 + 0.6, BTN_Y, BTN_Z), (W / 2 + BTN_RING_H + 1, BTN_Y, BTN_Z), BTN_RING_ID / 2), 'btn ring id')

    # --- 내부 마운팅 플레이트 ---
    plate = rbox(-xi + 0.6, xi - 0.6, plate_y0, plate_y1, T + 0.6, H - T - 0.6)
    for x, z in posts:
        cut(plate, cyl((x, plate_y0 - 1, z), (x, plate_y1 + 1, z), SCREW_CLR_D / 2), 'plate post hole')
    for x, z in screws:
        cut(plate, cyl((x, plate_y0 - 1, z), (x, plate_y1 + 1, z), BOSS_R + 0.6), 'plate notch')
    gx = int((xi - 4) // GRID_PITCH)
    z = 16.0
    while z <= H - 16.0:
        for i in range(-gx, gx + 1):
            x = i * GRID_PITCH
            cut(plate, cyl((x, plate_y0 - 1, z), (x, plate_y1 + 1, z), GRID_HOLE_D / 2), 'plate grid')
        z += GRID_PITCH

    # --- 상단 샤프트 클램프 + T-레일 ---
    r_out = SHAFT_D_UPPER / 2 + COLLAR_WALL
    yc = y_back + 1.0 + r_out
    z0, z1 = SLOT_Z0, SLOT_Z0 + RAIL_L
    clamp = collar(SHAFT_D_UPPER / 2 + FIT, r_out, z0, z1, [z0 + 10, z1 - 10])
    move(clamp, 0, yc, 0)
    yh0 = y_head0 + RAIL_CLR
    yh1 = y_neck0 - RAIL_CLR
    rail = rbox(-RAIL_HEAD_W / 2, RAIL_HEAD_W / 2, yh0, yh1, z0, z1)
    union(rail, rbox(-RAIL_NECK_W / 2, RAIL_NECK_W / 2, yh1 - 0.01, yc - r_out + 2, z0, z1), 'rail neck')
    union(clamp, rail, 'rail')
    cut(clamp, cyl((-MB_W, pin_y, pin_z), (MB_W, pin_y, pin_z), LOCK_PIN_D / 2), 'rail pin')

    return base, cover, plate, clamp, yc


def build_floor_clamp():
    r_in = SHAFT_D_LOWER / 2 + FIT
    r_out = r_in + COLLAR_WALL
    c = collar(r_in, r_out, -FC_LEN / 2, FC_LEN / 2, [0])

    ux, uy, uz = U010_W + 0.4, U010_T + 0.4, U010_H + 0.4
    hx, hz = ux + 2 * WALL, uz + 2 * WALL
    hous = rbox(-hx / 2, hx / 2, -WALL, uy, -hz / 2, hz / 2)
    cut(hous, rbox(-ux / 2, ux / 2, 0, uy + 1, -uz / 2, uz / 2), 'u010 pocket')
    cut(hous, rbox(-FW_X / 2, FW_X / 2, -WALL - 1, 0.1, -FW_Z / 2, FW_Z / 2), 'u010 window')
    rotx(hous, FLOOR_TILT)
    hy = -(r_out + FC_GAP)
    move(hous, 0, hy, 0)
    union(c, hous, 'housing')

    # 하부 크로스바(센서 삽입 경로 아래) + 양쪽 측판
    union(c, rbox(-hx / 2 - 3, hx / 2 + 3, -r_out - 2, -r_out + 3, -FC_LEN / 2, -FC_LEN / 2 + 6), 'crossbar')
    cy = hy + 3 * math.cos(math.radians(FLOOR_TILT))
    for s in (-1, 1):
        x0, x1 = sorted((s * (hx / 2 - 0.2), s * (hx / 2 + 3)))
        union(c, rbox(x0, x1, cy - 1, -r_out + 3, -FC_LEN / 2, 6), 'cheek')
    return c


def build_handle():
    r_in = SHAFT_D_UPPER / 2 + FIT
    r_out = r_in + HANDLE_WALL
    h = cyl((0, 0, 0), (0, 0, GRIP_Z), r_out)
    union(h, cyl((0, GRIP_BACK, GRIP_Z), (0, -GRIP_FRONT, GRIP_Z), GRIP_R), 'grip')
    union(h, sphere((0, GRIP_BACK, GRIP_Z), GRIP_R), 'grip end')
    union(h, sphere((0, -GRIP_FRONT, GRIP_Z), GRIP_R), 'grip tip')
    cut(h, cyl((0, 0, -1), (0, 0, SOCKET_DEPTH), r_in), 'socket')
    zt = GRIP_Z + GRIP_R
    cut(h, cyl((0, -MOTOR_Y, zt - MOTOR_DEPTH), (0, -MOTOR_Y, zt + 1), MOTOR_D / 2), 'motor pocket')
    cut(h, cyl((0, -MOTOR_Y, GRIP_Z - GRIP_R - 1), (0, -MOTOR_Y, zt - MOTOR_DEPTH + 0.1), WIRE_D / 2), 'wire')
    move(h, 0, 0, -SOCKET_DEPTH)   # 샤프트 상단 = Z 0
    return h


def build_reference():
    parts = [
        cyl((0, 0, 0), (0, 0, -460), SHAFT_D_UPPER / 2),
        cyl((0, 0, -450), (0, 0, -820), (SHAFT_D_UPPER + SHAFT_D_LOWER) / 4),
        cyl((0, 0, -810), (0, 0, -1160), SHAFT_D_LOWER / 2),
        cyl((0, 0, -1160), (0, 0, -1195), 10.0),
    ]
    return parts


# =====================================================================
# 4. 실행
# =====================================================================
def add_component(root, name, bodies):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = name
    out = []
    for i, b in enumerate(bodies):
        rb = comp.bRepBodies.add(b)
        rb.name = name if len(bodies) == 1 else '%s_%d' % (name, i + 1)
        out.append(rb)
    return comp, out


def run(context):
    global TBM
    app = adsk.core.Application.get()
    ui = app.userInterface
    try:
        LOG.clear()
        TBM = adsk.fusion.TemporaryBRepManager.get()

        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.DirectDesignType
        design.fusionUnitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
        root = design.rootComponent

        base, cover, plate, clamp, yc = build_enclosure()
        for b in (base, cover, plate, clamp):
            move(b, 0, -yc, BOX_ZB)       # 샤프트 축을 원점으로
        floor = move(build_floor_clamp(), 0, 0, FLOOR_CLAMP_Z)
        handle = build_handle()

        printable = [
            ('01_Box_Base', base),
            ('02_Box_Cover', cover),
            ('03_Internal_Plate', plate),
            ('04_Box_Shaft_Clamp', clamp),
            ('05_Floor_Sensor_Clamp', floor),
            ('06_T_Grip_Handle', handle),
        ]
        bodies = []
        for name, b in printable:
            _, rbs = add_component(root, name, [b])
            bodies.append((name, rbs[0]))
        add_component(root, 'REF_Cane_Shaft_NotPrinted', build_reference())

        # --- 저장 ---
        out_dir = os.path.join(os.path.dirname(os.path.realpath(__file__)), 'output')
        try:
            os.makedirs(out_dir, exist_ok=True)
        except Exception:
            out_dir = os.path.join(os.path.expanduser('~'), 'Documents', 'SmartCane_CAD_output')
            os.makedirs(out_dir, exist_ok=True)

        em = design.exportManager
        em.execute(em.createFusionArchiveExportOptions(os.path.join(out_dir, 'SmartCane.f3d')))
        em.execute(em.createSTEPExportOptions(os.path.join(out_dir, 'SmartCane.step'), root))

        lines = []
        for name, rb in bodies:
            opt = em.createSTLExportOptions(rb, os.path.join(out_dir, name + '.stl'))
            opt.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
            em.execute(opt)
            bb = rb.boundingBox
            size = [(bb.maxPoint.x - bb.minPoint.x) * 10, (bb.maxPoint.y - bb.minPoint.y) * 10,
                    (bb.maxPoint.z - bb.minPoint.z) * 10]
            vol = rb.volume                       # cm^3
            lines.append('%-24s %5.1f x %5.1f x %5.1f mm  %6.1f cm3  (PETG 100%%: %5.1f g)'
                         % (name, size[0], size[1], size[2], vol, vol * 1.27))

        report = '\n'.join(lines)
        if LOG:
            report += '\n\n[경고]\n' + '\n'.join(LOG)
        with open(os.path.join(out_dir, 'report.txt'), 'w', encoding='utf-8') as f:
            f.write(report + '\n')

        app.activeViewport.fit()
        ui.messageBox('완료: ' + out_dir + '\n\n' + report, 'SmartCane CAD')
    except Exception:
        if ui:
            ui.messageBox('실패:\n{}'.format(traceback.format_exc()), 'SmartCane CAD')
