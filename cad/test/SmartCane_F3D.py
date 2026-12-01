# -*- coding: utf-8 -*-
"""
Smart Cane (스마트 지팡이) - Fusion 360 모델 생성 스크립트
==========================================================
대상 프린터 : Creality Ender-3 V2 Neo / Ender-3 V3 SE (출력영역 220 x 220 x 250 mm)

실행하면:
  1) 새 Fusion 360 디자인에 전체 조립 모델(출력 부품 + 참고용 알루미늄 파이프/전장품)을 생성
  2) 홈 폴더의 SmartCane_Export 폴더에
       - SmartCane_Assembly.f3d  (Fusion 아카이브)
       - 출력 부품별 STL (참고용 REF_ 부품 제외)
     를 저장

좌표계 : Z = 위, +Y = 정면(카메라 방향), X = 좌우, 단위 mm (API 내부는 cm → 자동 변환)
지면(팁 바닥) = Z 0, 하우징 바닥 = Z0
"""
import adsk.core, adsk.fusion, traceback, os

# ============================================================
# 1. 설계 파라미터 (mm) - 여기만 바꾸면 전체가 다시 계산됩니다
# ============================================================
BED = (220.0, 220.0, 250.0)        # 프린터 출력 영역

Z0 = 1000.0                         # 하우징 하부 바닥 높이 (지면 기준) → 전체 길이 약 1,150 mm

# --- 전장 하우징 ---
W, D, R = 58.0, 46.0, 8.0           # 외곽 폭(X) x 깊이(Y), 모서리 R
T = 2.2                             # 벽 두께
LOWER_H, UPPER_H = 30.0, 70.0       # 하부 / 상부 케이스 높이
FLOOR, TOP = 2.5, 2.5               # 바닥 / 천장 두께
TONGUE_T, TONGUE_H = 1.0, 4.0       # 결합 턱(텅) 두께 / 높이
GROOVE_T = 1.1                      # 상부 홈 깊이(턱 두께 + 0.1 공차)
SOCK_L = 28.0                       # 파이프 소켓 길이
TUBE_UP_OD = 22.0                   # 상단 파이프 외경
TUBE_MID_OD = 19.0                  # 중단 파이프 외경
TUBE_LOW_OD = 16.0                  # 하단 파이프 외경
FIT = 0.15                          # 파이프 끼움 공차(반경)

CAM_WIN = (30.4, 18.4)              # 카메라 베젤 장착 구멍 (X x Z)
BTN_D = 12.2                        # 12 mm 패널형 푸시버튼 구멍
SW_D = 7.2                          # 전원 스위치(7 mm 래칭 버튼) 구멍
SPK_RING_ID = 28.4                  # Ø28 스피커 안착 링 내경

# --- 손잡이 ---
GRIP_R_BACK, GRIP_R_FRONT = 14.0, 16.0
GRIP_Y_BACK, GRIP_Y_FRONT = -18.0, 80.0
MOTOR_Y = 55.0                      # 코인 진동모터(Ø10 x 2.7, 1027) 위치
MOTOR_D, MOTOR_DEPTH = 10.6, 3.5

# --- 하단 센서 ---
SENSOR_Z = 130.0                    # 센서 클램프 중심 높이 (지면 기준)
SBOX = (36.0, 22.0, 26.0)           # 센서 박스 외곽 (X, Y, Z)
SWALL = 2.0
SENSOR_WIN = (20.0, 12.0)           # 센서 창 (VL53L1X 등 ToF 모듈)

# 파생값
ZJ = Z0 + LOWER_H                   # 상/하부 분할면
ZT = ZJ + UPPER_H                   # 하우징 상면
HZ = ZT - 12.0                      # 손잡이 스피곳 하단
GZ = HZ + 52.0                      # 그립 중심축 높이
CAM_Z = Z0 + 78.0
SPK_Z = Z0 + 52.0
BTN_Z = Z0 + 68.0

# ============================================================
# 2. 지오메트리 헬퍼 (TemporaryBRepManager 사용)
# ============================================================
app = None
TBM = None
UNION = DIFF = INTER = None


def cm(v):
    return v / 10.0


def pt(x, y, z):
    return adsk.core.Point3D.create(cm(x), cm(y), cm(z))


def box(c, s):
    obb = adsk.core.OrientedBoundingBox3D.create(
        pt(*c), adsk.core.Vector3D.create(1, 0, 0), adsk.core.Vector3D.create(0, 1, 0),
        cm(s[0]), cm(s[1]), cm(s[2]))
    return TBM.createBox(obb)


def cyl(p1, p2, r, r2=None):
    return TBM.createCylinderOrCone(pt(*p1), cm(r), pt(*p2), cm(r if r2 is None else r2))


def sph(c, r):
    return TBM.createSphere(pt(*c), cm(r))


def _bool(a, b, t, what):
    if not TBM.booleanOperation(a, b, t):
        raise RuntimeError('Boolean 실패: ' + what)
    return a


def union(a, *bs):
    for b in bs:
        _bool(a, b, UNION, 'union')
    return a


def cut(a, *bs):
    for b in bs:
        _bool(a, b, DIFF, 'cut')
    return a


def inter(a, b):
    return _bool(a, b, INTER, 'intersect')


def copy(b):
    return TBM.copy(b)


def _uvw(x, y, z, ax):
    return {'z': (x, y, z), 'y': (x, z, y), 'x': (y, z, x)}[ax]


def _xyz(u, v, w, ax):
    return {'z': (u, v, w), 'y': (u, w, v), 'x': (w, u, v)}[ax]


def rprism(c, s, r, ax='z'):
    """축(ax) 방향 모서리 4개가 R 처리된 직육면체"""
    cu, cv, cw = _uvw(*c, ax=ax)
    su, sv, sw = _uvw(*s, ax=ax)
    r = min(r, su / 2.0 - 0.05, sv / 2.0 - 0.05)
    if r <= 0.05:
        return box(c, s)
    b = box(c, _xyz(su - 2 * r, sv, sw, ax))
    union(b, box(c, _xyz(su, sv - 2 * r, sw, ax)))
    for du in (-1, 1):
        for dv in (-1, 1):
            pu, pv = cu + du * (su / 2 - r), cv + dv * (sv / 2 - r)
            union(b, cyl(_xyz(pu, pv, cw - sw / 2, ax), _xyz(pu, pv, cw + sw / 2, ax), r))
    return b


def zslab(z1, z2, w, d, r):
    """XY 라운드 사각형을 z1~z2 로 돌출"""
    return rprism((0, 0, (z1 + z2) / 2.0), (w, d, z2 - z1), r)


# ============================================================
# 3. 부품 모델링
# ============================================================
def make_handle():
    # 스피곳 (D컷: 회전 방지)
    spig = cyl((0, 0, HZ), (0, 0, HZ + 12.5), 10.0)
    inter(spig, box((8.5 - 15, 0, HZ + 6), (30, 30, 16)))
    neck = cyl((0, 0, HZ + 12), (0, 0, GZ), 14.0, 12.0)
    grip = cyl((0, GRIP_Y_BACK, GZ), (0, GRIP_Y_FRONT, GZ), GRIP_R_BACK, GRIP_R_FRONT)
    union(grip, sph((0, GRIP_Y_BACK, GZ), GRIP_R_BACK), sph((0, GRIP_Y_FRONT, GZ), GRIP_R_FRONT))
    grip_shape = copy(grip)                       # 모터 커버 곡면용
    body = union(spig, neck, grip)

    recess_top = GZ - 12.5
    cut(body,
        cyl((0, MOTOR_Y, GZ - 25), (0, MOTOR_Y, recess_top), 7.1),                    # 커버 자리
        cyl((0, MOTOR_Y, recess_top - 1), (0, MOTOR_Y, recess_top + MOTOR_DEPTH), MOTOR_D / 2),
        cyl((0, MOTOR_Y, recess_top + 2), (0, MOTOR_Y, GZ - 6), 1.8),                 # 배선 수직
        cyl((0, MOTOR_Y, GZ - 7), (0, 0, GZ - 7), 1.8),                               # 배선 수평
        cyl((0, 0, HZ - 1), (0, 0, GZ - 5.5), 2.5))                                   # 배선 → 하우징

    cover = cyl((0, MOTOR_Y, GZ - 25), (0, MOTOR_Y, recess_top), 7.0)
    inter(cover, grip_shape)                                                            # 그립 곡면과 일치
    return body, cover


def make_upper():
    b = zslab(ZJ, ZT, W, D, R)
    cut(b,
        zslab(ZJ - 1, ZT - TOP, W - 2 * T, D - 2 * T, R - T),
        zslab(ZJ - 1, ZJ + TONGUE_H + 0.2, W - 2 * T + 2 * GROOVE_T, D - 2 * T + 2 * GROOVE_T, R - T + GROOVE_T))
    # 손잡이 결합 보스 + 스피커 링
    union(b, cyl((0, 0, ZT - 12.2), (0, 0, ZT - TOP + 0.5), 14.0))
    ring = cyl((0, D / 2 - T + 0.3, SPK_Z), (0, D / 2 - T - 3.0, SPK_Z), SPK_RING_ID / 2 + 1.8)
    cut(ring, cyl((0, D / 2 - T + 1, SPK_Z), (0, D / 2 - T - 4, SPK_Z), SPK_RING_ID / 2))
    union(b, ring)
    # 손잡이 D컷 구멍
    hole = cyl((0, 0, ZT - 13), (0, 0, ZT + 1), 10.2)
    inter(hole, box((8.7 - 15, 0, ZT - 6), (30, 30, 20)))
    cut(b, hole)
    # 카메라 베젤 구멍
    cut(b, box((0, D / 2 - T / 2, CAM_Z), (CAM_WIN[0], T * 3, CAM_WIN[1])))
    # 스피커 그릴 (19 홀)
    pts = [(0, 0)] + [(4 * c, 4 * s) for c, s in
                      [(1, 0), (.5, .866), (-.5, .866), (-1, 0), (-.5, -.866), (.5, -.866)]]
    pts += [(8 * c, 8 * s) for c, s in
            [(1, 0), (.866, .5), (.5, .866), (0, 1), (-.5, .866), (-.866, .5),
             (-1, 0), (-.866, -.5), (-.5, -.866), (0, -1), (.5, -.866), (.866, -.5)]]
    for dx, dz in pts:
        cut(b, cyl((dx, D / 2 - T - 1, SPK_Z + dz), (dx, D / 2 + 1, SPK_Z + dz), 1.0))
    # 측면 버튼, 결합 나사(M2) 구멍
    cut(b, cyl((W / 2 - T - 1, 0, BTN_Z), (W / 2 + 1, 0, BTN_Z), BTN_D / 2))
    cut(b, cyl((0, -D / 2 - 1, ZJ + 2), (0, D / 2 + 1, ZJ + 2), 1.1))
    return b


def make_lower():
    b = zslab(Z0, ZJ, W, D, R)
    cut(b, zslab(Z0 + FLOOR, ZJ + 1, W - 2 * T, D - 2 * T, R - T))
    # 결합 턱
    tongue = zslab(ZJ - 0.5, ZJ + TONGUE_H, W - 2 * T + 2 * TONGUE_T, D - 2 * T + 2 * TONGUE_T, R - T + TONGUE_T)
    cut(tongue, zslab(ZJ - 1, ZJ + TONGUE_H + 1, W - 2 * T, D - 2 * T, R - T))
    union(b, tongue)
    # 나사 패드 (앞/뒤)
    yi = D / 2 - T
    for s in (1, -1):
        y1, y2 = yi - 4.0, yi + 0.5
        union(b, box((0, s * (y1 + y2) / 2, (Z0 + 1 + ZJ + TONGUE_H) / 2), (10, y2 - y1, ZJ + TONGUE_H - Z0 - 1)))
        cut(b, cyl((0, s * (yi - 4.5), ZJ + 2), (0, s * (D / 2 + 1), ZJ + 2), 0.8))
    # 파이프 소켓 + 45° 보강 콘
    union(b, cyl((0, 0, Z0 - SOCK_L), (0, 0, Z0 + 1), 15.0),
          cyl((0, 0, Z0 - 8), (0, 0, Z0 + 0.5), 15.0, 22.5))
    cut(b,
        cyl((0, 0, Z0 - SOCK_L - 1), (0, 0, Z0), TUBE_UP_OD / 2 + FIT),
        cyl((0, 0, Z0 - 14), (20, 0, Z0 - 14), 1.25),                          # M3 고정나사
        cyl((20, 0, Z0 - 10), (20, 0, Z0 + 5), 2.5),                           # 센서 케이블
        rprism((-12, -D / 2, Z0 + 10), (10, 8, 4), 1.9, 'y'),                  # USB-C
        cyl((W / 2 - T - 1, 0, Z0 + 16), (W / 2 + 1, 0, Z0 + 16), SW_D / 2))   # 전원 스위치
    return b


def make_bezel():
    b = rprism((0, D / 2 + 1.0, CAM_Z), (CAM_WIN[0] + 3.6, 2.0, CAM_WIN[1] + 3.6), 3.0, 'y')
    union(b, box((0, D / 2 - T / 2 + 0.05, CAM_Z), (CAM_WIN[0] - 0.4, T + 0.1, CAM_WIN[1] - 0.4)))
    cut(b, box((0, D / 2, CAM_Z), (22, 10, 12)))
    return b


def make_sensor():
    sz = SENSOR_Z
    sy = 11.0 + SBOX[1] / 2
    b = cyl((0, 0, sz - 10), (0, 0, sz + 10), 13.0)
    union(b, box((0, -15, sz), (12, 10, 20)),
          box((0, 9, sz), (16, 8, 20)),
          rprism((0, sy, sz), SBOX, 3.0, 'y'))
    zb = sz - SBOX[2] / 2
    cut(b,
        rprism((0, sy, (zb - 1 + sz + SBOX[2] / 2 - SWALL) / 2),
               (SBOX[0] - 2 * SWALL, SBOX[1] - 2 * SWALL, SBOX[2] - SWALL + 1), 1.0),
        box((0, sy + SBOX[1] / 2, sz + 1), (SENSOR_WIN[0], 6, SENSOR_WIN[1])),
        cyl((0, 0, sz - 11), (0, 0, sz + 11), TUBE_LOW_OD / 2 + FIT),
        box((0, -13, sz), (2, 16, 22)),
        cyl((-8, -15, sz), (8, -15, sz), 1.7))
    lid = rprism((0, sy, zb - 1), (SBOX[0], SBOX[1], 2), 3.0)
    union(lid, rprism((0, sy, zb + 1.5), (SBOX[0] - 2 * SWALL - 0.4, SBOX[1] - 2 * SWALL - 0.4, 3), 1.2))
    cut(lid, cyl((10, sy, zb - 3), (10, sy, zb + 4), 2.5))
    return b, lid


def make_tip():
    r = 12.5
    b = cyl((0, 0, r), (0, 0, 42), r)
    union(b, sph((0, 0, r), r))
    inter(b, box((0, 0, 22.5), (40, 40, 41)))   # 바닥 평탄면(z=2)
    cut(b, cyl((0, 0, 14), (0, 0, 43), TUBE_LOW_OD / 2 + FIT))
    return b


def tube(z1, z2, od, wall=1.0):
    t = cyl((0, 0, z1), (0, 0, z2), od / 2)
    return cut(t, cyl((0, 0, z1 - 1), (0, 0, z2 + 1), od / 2 - wall))


# ============================================================
# 4. 조립 / 외형색 / 내보내기
# ============================================================
_base_app = None


def _appearance(design, name, rgb):
    global _base_app
    try:
        if _base_app is None:
            for ln in ('Fusion Appearance Library', 'Fusion 360 Appearance Library'):
                lib = app.materialLibraries.itemByName(ln)
                if lib:
                    for an in ('Plastic - Matte (Black)', 'Plastic - Glossy (Black)', 'Plastic - Glossy (White)'):
                        a = lib.appearances.itemByName(an)
                        if a:
                            _base_app = a
                            break
                if _base_app:
                    break
        if _base_app is None:
            return None
        a = design.appearances.itemByName(name) or design.appearances.addByCopy(_base_app, name)
        cp = adsk.core.ColorProperty.cast(a.appearanceProperties.itemByName('Color'))
        if cp:
            cp.value = adsk.core.Color.create(rgb[0], rgb[1], rgb[2], 0)
        return a
    except:
        return None


def add_part(design, root, name, tbody, rgb, printable, registry):
    occ = root.occurrences.addNewComponent(adsk.core.Matrix3D.create())
    comp = occ.component
    comp.name = name
    body = comp.bRepBodies.add(tbody)
    body.name = name
    a = _appearance(design, 'SC_' + name, rgb)
    if a:
        body.appearance = a
    registry.append((name, body, printable))
    return body


def run(context):
    global app, TBM, UNION, DIFF, INTER
    ui = None
    try:
        app = adsk.core.Application.get()
        ui = app.userInterface
        TBM = adsk.fusion.TemporaryBRepManager.get()
        UNION = adsk.fusion.BooleanTypes.UnionBooleanType
        DIFF = adsk.fusion.BooleanTypes.DifferenceBooleanType
        INTER = adsk.fusion.BooleanTypes.IntersectionBooleanType

        doc = app.documents.add(adsk.core.DocumentTypes.FusionDesignDocumentType)
        design = adsk.fusion.Design.cast(app.activeProduct)
        design.designType = adsk.fusion.DesignTypes.DirectDesignType
        design.fusionUnitsManager.distanceDisplayUnits = adsk.fusion.DistanceUnits.MillimeterDistanceUnits
        root = design.rootComponent   # 루트 컴포넌트 이름은 API로 변경 불가 (문서 저장 시 이름 지정)

        BLACK, WHITE, RED, GREY = (35, 35, 38), (240, 240, 240), (200, 25, 30), (190, 192, 196)
        reg = []
        handle, cover = make_handle()
        add_part(design, root, '01_Handle_Grip', handle, BLACK, True, reg)
        add_part(design, root, '02_Motor_Cover', cover, BLACK, True, reg)
        add_part(design, root, '03_Housing_Upper', make_upper(), BLACK, True, reg)
        add_part(design, root, '04_Camera_Bezel', make_bezel(), WHITE, True, reg)
        add_part(design, root, '05_Housing_Lower', make_lower(), BLACK, True, reg)
        sens, lid = make_sensor()
        add_part(design, root, '06_Sensor_Box_Clamp', sens, BLACK, True, reg)
        add_part(design, root, '07_Sensor_Lid', lid, BLACK, True, reg)
        add_part(design, root, '08_Tip_TPU', make_tip(), RED, True, reg)

        # ----- 참고용 (출력 안 함) -----
        add_part(design, root, 'REF_Tube_Upper_D22', tube(Z0 - 420, Z0, TUBE_UP_OD), GREY, False, reg)
        add_part(design, root, 'REF_Tube_Mid_D19', tube(300, 700, TUBE_MID_OD), GREY, False, reg)
        add_part(design, root, 'REF_Tube_Lower_D16', tube(14, 420, TUBE_LOW_OD), GREY, False, reg)
        add_part(design, root, 'REF_Lock_Collar_1', tube(Z0 - 430, Z0 - 405, 27, 2.5), BLACK, False, reg)
        add_part(design, root, 'REF_Lock_Collar_2', tube(290, 315, 24, 2.5), BLACK, False, reg)
        add_part(design, root, 'REF_LiPo_103450', box((0, 0, Z0 + FLOOR + 5.5), (50, 34, 10)), (220, 180, 40), False, reg)
        add_part(design, root, 'REF_PCB_Stack', box((0, -2, ZJ + 18), (45, 26, 24)), (30, 120, 60), False, reg)
        add_part(design, root, 'REF_Speaker_D28', cyl((0, D / 2 - T - 0.5, SPK_Z), (0, D / 2 - T - 5, SPK_Z), 14), GREY, False, reg)

        app.activeViewport.fit()

        # ----- 출력 크기 검사 -----
        report = []
        for name, body, printable in reg:
            if not printable:
                continue
            bb = body.boundingBox
            dims = sorted([(bb.maxPoint.x - bb.minPoint.x) * 10, (bb.maxPoint.y - bb.minPoint.y) * 10,
                           (bb.maxPoint.z - bb.minPoint.z) * 10])
            ok = dims[0] <= min(BED) and dims[1] <= sorted(BED)[1] and dims[2] <= max(BED)
            report.append('%s : %.0f x %.0f x %.0f mm  %s' % (name, dims[2], dims[1], dims[0], 'OK' if ok else '★초과'))

        # ----- 내보내기 -----
        out = os.path.join(os.path.expanduser('~'), 'SmartCane_Export')
        if not os.path.isdir(out):
            os.makedirs(out)
        em = design.exportManager
        msgs = []
        try:
            em.execute(em.createFusionArchiveExportOptions(os.path.join(out, 'SmartCane_Assembly.f3d'), root))
            msgs.append('F3D 저장 완료')
        except:
            msgs.append('F3D 자동 저장 실패 → 파일 > 내보내기 > .f3d 로 저장하세요')
        for name, body, printable in reg:
            if printable:
                o = em.createSTLExportOptions(body, os.path.join(out, name + '.stl'))
                o.meshRefinement = adsk.fusion.MeshRefinementSettings.MeshRefinementHigh
                em.execute(o)
        msgs.append('STL %d개 저장 완료' % sum(1 for r in reg if r[2]))

        ui.messageBox('스마트 지팡이 모델 생성 완료\n\n저장 위치: %s\n%s\n\n[출력 크기 검사 - 베드 %dx%dx%d]\n%s'
                      % (out, '\n'.join(msgs), BED[0], BED[1], BED[2], '\n'.join(report)))
    except:
        if ui:
            ui.messageBox('오류:\n{}'.format(traceback.format_exc()))
