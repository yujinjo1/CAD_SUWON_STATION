import ezdxf
from ezdxf.math import Vec2, Vec3
import math
from collections import deque
import os
from datetime import datetime
import sys


def exception_handler(exctype, value, tb):
    print(f"[오류] {exctype.__name__}: {value}")
    import traceback as tb_mod
    tb_mod.print_tb(tb)


sys.excepthook = exception_handler


class StairEscalatorElevatorDetector:
    ORIGINAL_NEIGHBOR_DISTANCE = 600.0
    ORIGINAL_CLUSTER_DISTANCE = 3000.0
    SCALE = 1.0

    MIN_LINES_IN_STAIR = 15
    MAX_GROUP_SIZE = 50

    # ============================================================
    # 공통 유틸
    # ============================================================
    @staticmethod
    def get_direction(line):
        s = Vec2(line.dxf.start.x, line.dxf.start.y)
        e = Vec2(line.dxf.end.x, line.dxf.end.y)
        diff = e - s
        return diff.normalize() if diff.magnitude > 1e-10 else Vec2(1, 0)

    @staticmethod
    def get_midpoint(line):
        s = Vec2(line.dxf.start.x, line.dxf.start.y)
        e = Vec2(line.dxf.end.x, line.dxf.end.y)
        return (s + e) * 0.5

    @staticmethod
    def get_length(line):
        return Vec3(line.dxf.start).distance(Vec3(line.dxf.end))

    @staticmethod
    def estimate_scale(lines):
        if not lines:
            return 1.0
        longest = max(StairEscalatorElevatorDetector.get_length(l) for l in lines)
        return longest / 10000.0  # 10m 정도 기준

    @staticmethod
    def apply_scale():
        s = StairEscalatorElevatorDetector.SCALE
        StairEscalatorElevatorDetector.NEIGHBOR_DISTANCE = (
            StairEscalatorElevatorDetector.ORIGINAL_NEIGHBOR_DISTANCE * s
        )
        StairEscalatorElevatorDetector.CLUSTER_DISTANCE = (
            StairEscalatorElevatorDetector.ORIGINAL_CLUSTER_DISTANCE * s
        )

    # ============================================================
    # 계단 유틸
    # ============================================================
    @staticmethod
    def are_parallel(line1, line2):
        d1 = StairEscalatorElevatorDetector.get_direction(line1)
        d2 = StairEscalatorElevatorDetector.get_direction(line2)
        return abs(d1.dot(d2)) > math.cos(5 * math.pi / 180.0)

    @staticmethod
    def are_close(line1, line2):
        m1 = StairEscalatorElevatorDetector.get_midpoint(line1)
        m2 = StairEscalatorElevatorDetector.get_midpoint(line2)
        d = StairEscalatorElevatorDetector.get_direction(line1)
        perp = Vec2(-d.y, d.x)
        diff = m2 - m1
        perp_dist = abs(diff.dot(perp))
        return perp_dist < StairEscalatorElevatorDetector.NEIGHBOR_DISTANCE

    @staticmethod
    def find_parallel_groups(lines):
        groups = []
        visited = set()
        for i, base in enumerate(lines):
            if i in visited:
                continue
            group = [base]
            visited.add(i)
            q = deque([i])
            while q:
                idx = q.popleft()
                cur = lines[idx]
                for j, other in enumerate(lines):
                    if j in visited:
                        continue
                    if (
                        StairEscalatorElevatorDetector.are_parallel(cur, other)
                        and StairEscalatorElevatorDetector.are_close(cur, other)
                    ):
                        visited.add(j)
                        group.append(other)
                        q.append(j)
            if len(group) >= StairEscalatorElevatorDetector.MIN_LINES_IN_STAIR:
                groups.append(group)
        return groups

    @staticmethod
    def split_large_groups(groups):
        result = []
        for g in groups:
            if len(g) <= StairEscalatorElevatorDetector.MAX_GROUP_SIZE:
                result.append(g)
            else:
                used = set()
                for i, line in enumerate(g):
                    if i in used:
                        continue
                    sub = [line]
                    used.add(i)
                    m1 = StairEscalatorElevatorDetector.get_midpoint(line)
                    for j, other in enumerate(g):
                        if j in used:
                            continue
                        if (
                            m1.distance(
                                StairEscalatorElevatorDetector.get_midpoint(other)
                            )
                            < StairEscalatorElevatorDetector.NEIGHBOR_DISTANCE * 5
                        ):
                            sub.append(other)
                            used.add(j)
                    if len(sub) >= StairEscalatorElevatorDetector.MIN_LINES_IN_STAIR:
                        result.append(sub)
        return result

    @staticmethod
    def get_center(group):
        xs, ys, n = 0.0, 0.0, 0
        for l in group:
            xs += l.dxf.start[0] + l.dxf.end[0]
            ys += l.dxf.start[1] + l.dxf.end[1]
            n += 2
        return Vec3(xs / n, ys / n, 0) if n else Vec3(0, 0, 0)

    @staticmethod
    def cluster_groups(groups):
        clusters = []
        used = set()
        for i, g1 in enumerate(groups):
            if i in used:
                continue
            set_group = [g1]
            used.add(i)
            q = deque([i])
            while q:
                idx = q.popleft()
                c1 = StairEscalatorElevatorDetector.get_center(groups[idx])
                for j, g2 in enumerate(groups):
                    if j in used:
                        continue
                    c2 = StairEscalatorElevatorDetector.get_center(g2)
                    if (
                        c1.distance(c2)
                        < StairEscalatorElevatorDetector.CLUSTER_DISTANCE
                    ):
                        set_group.append(g2)
                        used.add(j)
                        q.append(j)
            clusters.append(set_group)
        return clusters

    # ============================================================
    # 에스컬레이터 유틸 (새 로직: 레일 + 발판)
    # ============================================================
    @staticmethod
    def is_perpendicular(line, dir_ref, tol_deg=15.0):
        d = StairEscalatorElevatorDetector.get_direction(line)
        dot = d.dot(dir_ref)
        # 90 ± tol_deg 안에 들어오면 직교로 본다
        return abs(dot) < math.cos(math.radians(90 - tol_deg))

    @staticmethod
    def cluster_escalator_centers(points):
        """
        points: [(Vec2_center, steps_list), ...]
        반환: [(cx, cy, all_steps), ...]
        """
        if not points:
            return []

        SEPARATION_DIST = 1500 * (StairEscalatorElevatorDetector.SCALE or 1.0)
        result = []
        used = [False] * len(points)

        for i in range(len(points)):
            if used[i]:
                continue

            base_center, base_steps = points[i]
            cluster = [points[i]]
            used[i] = True

            for j in range(len(points)):
                if used[j]:
                    continue
                other_center, _ = points[j]
                if base_center.distance(other_center) < SEPARATION_DIST:
                    used[j] = True
                    cluster.append(points[j])

            sx = sum(p[0].x for p in cluster) / len(cluster)
            sy = sum(p[0].y for p in cluster) / len(cluster)

            all_steps = []
            for _, steps in cluster:
                all_steps.extend(steps)

            result.append((sx, sy, all_steps))

        return result

    @staticmethod
    def get_rail_candidates(all_lines, min_len):
        """길이가 충분히 긴 선분들을 레일 후보로 사용"""
        return [
            ln for ln in all_lines
            if StairEscalatorElevatorDetector.get_length(ln) >= min_len
        ]

    @staticmethod
    def rail_gap(r1, r2):
        """두 레일 사이의 수직 거리(간격)"""
        d = StairEscalatorElevatorDetector.get_direction(r1)
        perp = Vec2(-d.y, d.x)
        m1 = StairEscalatorElevatorDetector.get_midpoint(r1)
        m2 = StairEscalatorElevatorDetector.get_midpoint(r2)
        return abs((m2 - m1).dot(perp))

    @staticmethod
    def is_between(mh, r1, r2):
        """발판 중점 mh가 두 레일을 잇는 선분 구간 사이에 있는지"""
        m1 = StairEscalatorElevatorDetector.get_midpoint(r1)
        m2 = StairEscalatorElevatorDetector.get_midpoint(r2)
        rv = Vec2(m2.x - m1.x, m2.y - m1.y)
        if rv.magnitude < 1e-6:
            return False
        sv = Vec2(mh.x - m1.x, mh.y - m1.y)
        t = sv.dot(rv.normalize())
        return 0 <= t <= rv.magnitude

    @staticmethod
    def detect_escalator_pairs(all_lines):
        """
        레일 2개 + 다수의 발판 패턴으로 에스컬레이터 검출
        반환: (pair_centers, detected_lines)
          - pair_centers: [(Vec2_center, [step_lines]), ...]
        """
        s = StairEscalatorElevatorDetector.SCALE or 1.0

        RAIL_MIN_LEN = 2000 * s
        STEP_MIN_LEN = 80 * s
        STEP_MAX_LEN = 600 * s
        MIN_STEPS = 6
        MIN_RAIL_GAP = 300 * s
        MAX_RAIL_GAP = 1500 * s

        rails = StairEscalatorElevatorDetector.get_rail_candidates(all_lines, RAIL_MIN_LEN)
        pair_centers = []
        detected_lines = []

        for i in range(len(rails)):
            for j in range(i + 1, len(rails)):
                r1, r2 = rails[i], rails[j]

                # 방향 평행 여부
                if not StairEscalatorElevatorDetector.are_parallel(r1, r2):
                    continue

                # 레일 간격
                gap = StairEscalatorElevatorDetector.rail_gap(r1, r2)
                if not (MIN_RAIL_GAP <= gap <= MAX_RAIL_GAP):
                    continue

                rail_dir = StairEscalatorElevatorDetector.get_direction(r1)
                step_count = 0
                matched_steps = []

                for h in all_lines:
                    if h is r1 or h is r2:
                        continue

                    L = StairEscalatorElevatorDetector.get_length(h)
                    if not (STEP_MIN_LEN <= L <= STEP_MAX_LEN):
                        continue

                    if not StairEscalatorElevatorDetector.is_perpendicular(h, rail_dir):
                        continue

                    mh = StairEscalatorElevatorDetector.get_midpoint(h)
                    if StairEscalatorElevatorDetector.is_between(mh, r1, r2):
                        step_count += 1
                        matched_steps.append(h)

                if step_count >= MIN_STEPS:
                    m1 = StairEscalatorElevatorDetector.get_midpoint(r1)
                    m2 = StairEscalatorElevatorDetector.get_midpoint(r2)
                    cx, cy = (m1.x + m2.x) / 2.0, (m1.y + m2.y) / 2.0
                    pair_centers.append((Vec2(cx, cy), matched_steps))
                    detected_lines.extend([r1, r2] + matched_steps)

        print(f"[ESC] 레일쌍 기반 center 후보 수: {len(pair_centers)}")
        return pair_centers, detected_lines

    @staticmethod
    def detect_escalator_single(all_lines):
        """
        짝이 없는 단일 레일도 에스컬레이터일 수 있으므로
        레일 하나만 보고도 발판 패턴이 있으면 center 검출
        반환: (single_centers, detected_lines)
        """
        s = StairEscalatorElevatorDetector.SCALE or 1.0

        RAIL_MIN_LEN = 2000 * s
        STEP_MIN_LEN = 80 * s
        STEP_MAX_LEN = 600 * s
        MIN_STEPS = 6
        MARGIN = 300 * s

        rails = StairEscalatorElevatorDetector.get_rail_candidates(all_lines, RAIL_MIN_LEN)
        single_centers = []
        detected_lines = []

        for rail in rails:
            rail_dir = StairEscalatorElevatorDetector.get_direction(rail)
            step_count = 0
            matched_steps = []

            rx_min = min(rail.dxf.start.x, rail.dxf.end.x)
            rx_max = max(rail.dxf.start.x, rail.dxf.end.x)
            ry_min = min(rail.dxf.start.y, rail.dxf.end.y)
            ry_max = max(rail.dxf.start.y, rail.dxf.end.y)

            for h in all_lines:
                if h is rail:
                    continue

                L = StairEscalatorElevatorDetector.get_length(h)
                if not (STEP_MIN_LEN <= L <= STEP_MAX_LEN):
                    continue

                if not StairEscalatorElevatorDetector.is_perpendicular(h, rail_dir):
                    continue

                m = StairEscalatorElevatorDetector.get_midpoint(h)

                if (rx_min - MARGIN <= m.x <= rx_max + MARGIN and
                        ry_min - MARGIN <= m.y <= ry_max + MARGIN):
                    step_count += 1
                    matched_steps.append(h)

            if step_count >= MIN_STEPS:
                mid = StairEscalatorElevatorDetector.get_midpoint(rail)
                single_centers.append((Vec2(mid.x, mid.y), matched_steps))
                detected_lines.extend([rail] + matched_steps)

        print(f"[ESC] 단일 레일 기반 center 후보 수: {len(single_centers)}")
        return single_centers, detected_lines

    # ============================================================
    # 엘리베이터 입구 검출 관련 유틸 (ARC 접촉 체크)
    # ============================================================
    @staticmethod
    def is_touching_arc(line, arcs, tol=0.001):
        """
        선분 line 의 두 끝점이 ARC 의 시작/끝점과 거의 같으면
        '호와 이어진 선분'이라고 보고 True 반환.
        """
        p1 = Vec2(line.dxf.start.x, line.dxf.start.y)
        p2 = Vec2(line.dxf.end.x, line.dxf.end.y)

        for arc in arcs:
            try:
                sp = arc.start_point  # ezdxf ARC의 시작점
                ep = arc.end_point    # ezdxf ARC의 끝점
            except AttributeError:
                continue

            a1 = Vec2(sp.x, sp.y)
            a2 = Vec2(ep.x, ep.y)

            if p1.distance(a1) < tol or p1.distance(a2) < tol:
                return True
            if p2.distance(a1) < tol or p2.distance(a2) < tol:
                return True

        return False

    # ============================================================
    # 엘리베이터 입구 검출 (길이 1.89 / 0.92, ARC와 이어진 선분 제외)
    # ============================================================
    @staticmethod
    def detect_elevator_entrances_by_length(all_entities):
        """
        AA-STXS 레이어에서
        - 길이 ≈ 1.89
        - 길이 ≈ 0.92
        인 선분의 중점을 엘리베이터 입구로 사용.
        단, 같은 레이어의 ARC와 이어진(끝점이 접하는) 선분은 제외.
        """
        TARGET_LENGTHS = [1.89, 0.92]
        TOL = 0.05  # 길이 허용 오차

        arcs = [
            e
            for e in all_entities
            if e.dxftype() == "ARC"
            and e.dxf.layer
            and e.dxf.layer.upper() == "AA-STXS"
        ]

        entrances = []

        for ln in all_entities:
            if ln.dxftype() != "LINE":
                continue
            if not ln.dxf.layer:
                continue
            if ln.dxf.layer.upper() != "AA-STXS":
                continue

            length = StairEscalatorElevatorDetector.get_length(ln)

            if StairEscalatorElevatorDetector.is_touching_arc(ln, arcs):
                print(f"[ELEV SKIP] ARC와 이어진 선분 (길이 {length:.4f}) → 제외")
                continue

            for target in TARGET_LENGTHS:
                if abs(length - target) <= TOL:
                    mid = StairEscalatorElevatorDetector.get_midpoint(ln)
                    pt = Vec3(mid.x, mid.y, 0)
                    entrances.append(pt)
                    print(
                        f"[ELEV LEN] 길이 {length:.4f} (타겟 {target}) → "
                        f"입구점 ({pt.x:.4f}, {pt.y:.4f})"
                    )
                    break

        print(f"[ELEV LEN] 검출된 엘리베이터 입구 수: {len(entrances)}")
        return entrances


def main():
    # 처리할 파일 리스트
    input_files = [
        r"C:\Users\yujinjo\cad\B2F_2_stairs_only.dxf",
        r"C:\Users\yujinjo\cad\B4F_stairs_only.dxf",
        r"C:\Users\yujinjo\cad\B3F_stairs_only.dxf"
    ]

    output_dir = r"C:\Users\yujinjo\cad\OUTPUT"
    os.makedirs(output_dir, exist_ok=True)

    for input_file in input_files:
        if not os.path.exists(input_file):
            print(f"[건너뛰기] {os.path.basename(input_file)} 파일이 존재하지 않습니다\n")
            continue

        print(f"\n{'='*60}")
        print(f"[처리 중] {os.path.basename(input_file)}")
        print(f"{'='*60}\n")

        process_single_file(input_file, output_dir)


def process_single_file(input_file, output_dir):

    doc = ezdxf.readfile(input_file)
    msp = doc.modelspace()

    # --- 계단에 사용할 레이어 ---
    stair_layers = ["AA-MKXS-PATT", "AA-PATT-LIN1", "AA-STXM-STRS"]
    ignore_layers = ["AA-MKXS-TEXT", "AA-MKXS-SYMB"]

    stair_lines = [
        e
        for e in msp
        if e.dxftype() == "LINE"
        and e.dxf.layer.upper() not in ignore_layers
        and e.dxf.layer.upper() in [x.upper() for x in stair_layers]
    ]

    # 스케일 추정 + 계단용 거리 반영
    StairEscalatorElevatorDetector.SCALE = (
        StairEscalatorElevatorDetector.estimate_scale(stair_lines)
    )
    StairEscalatorElevatorDetector.apply_scale()
    print(f"[INFO] SCALE = {StairEscalatorElevatorDetector.SCALE:.3f}")
    print(f"[INFO] NEIGHBOR_DISTANCE = {StairEscalatorElevatorDetector.NEIGHBOR_DISTANCE:.3f}")
    print(f"[INFO] CLUSTER_DISTANCE  = {StairEscalatorElevatorDetector.CLUSTER_DISTANCE:.3f}")

    # 전체 엔티티 / LINE
    all_entities = [e for e in msp]
    all_lines = [e for e in all_entities if e.dxftype() == "LINE"]

    # =====================================================
    # 에스컬레이터 검출 (레일쌍 + 단일 레일 → center 클러스터링)
    # =====================================================
    pair_centers, pair_lines = StairEscalatorElevatorDetector.detect_escalator_pairs(all_lines)
    single_centers, single_lines = StairEscalatorElevatorDetector.detect_escalator_single(all_lines)

    all_centers_vec2 = pair_centers + single_centers
    all_detected_lines = pair_lines + single_lines  # 필요하면 나중에 시각화용 사용

    esc_data = StairEscalatorElevatorDetector.cluster_escalator_centers(all_centers_vec2)
    print(f"[ESC] 최종 에스컬레이터 개수(중복 제거 후): {len(esc_data)}")

    # =====================================================
    # 엘리베이터 입구 (길이 기반 + ARC 접촉 제외)
    # =====================================================
    elevator_entrances = (
        StairEscalatorElevatorDetector.detect_elevator_entrances_by_length(
            all_entities
        )
    )

    # === 기존 원 삭제 ===
    for e in list(msp):
        if e.dxftype() == "point" and e.dxf.layer in [
            "ENTRANCE_MARKS",
            "ESCALATOR_MARKS",
            "ELEVATOR_MARKS",
        ]:
            msp.delete_entity(e)

    # 레이어 생성
    if "ENTRANCE_MARKS" not in doc.layers:
        doc.layers.add("ENTRANCE_MARKS", color=1)   # 빨강: 계단
    if "ESCALATOR_MARKS" not in doc.layers:
        doc.layers.add("ESCALATOR_MARKS", color=3)  # 초록/파랑: 에스컬레이터
    if "ELEVATOR_MARKS" not in doc.layers:
        doc.layers.add("ELEVATOR_MARKS", color=4)   # 다른 색: 엘리베이터

    # 🟢 에스컬레이터 표시 (center에 원)
    for cx, cy, steps in esc_data:
        msp.add_point(
            (cx, cy, 0),
            
            dxfattribs={"layer": "ESCALATOR_MARKS", "color": 3},
        )
        print(f"[에스컬레이터] 위치: ({cx:.4f}, {cy:.4f}), 발판 수={len(steps)}")

    # 🟢 엘리베이터 입구 표시
    for pt in elevator_entrances:
        msp.add_point(
            (pt.x, pt.y, 0),
            
            dxfattribs={"layer": "ELEVATOR_MARKS", "color": 4},
        )
        print(f"[엘리베이터] 입구점: ({pt.x:.4f}, {pt.y:.4f})")

    # 계단 중심 표시
    groups = StairEscalatorElevatorDetector.find_parallel_groups(stair_lines)
    groups = StairEscalatorElevatorDetector.split_large_groups(groups)
    clusters = StairEscalatorElevatorDetector.cluster_groups(groups)

    for c in clusters:
        pt = StairEscalatorElevatorDetector.get_center([l for g in c for l in g])
        msp.add_point(
            (pt.x, pt.y, 0),
            
            dxfattribs={"layer": "ENTRANCE_MARKS", "color": 1},
        )

    # === 파일 저장 ===
    base_name = os.path.splitext(os.path.basename(input_file))[0]
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = os.path.join(output_dir, f"ele_{base_name}_{timestamp}.dxf")

    try:
        doc.saveas(out_path)
    except PermissionError:
        print(f"[경고] 파일이 사용 중입니다. 다른 이름으로 저장합니다.")
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        out_path = os.path.join(output_dir, f"ele_{base_name}_{timestamp}.dxf")
        doc.saveas(out_path)

    print(f"\n[OK] 저장 완료: {os.path.basename(out_path)}")
    print(f"  - 계단: {len(clusters)}개")
    print(f"  - 에스컬레이터: {len(esc_data)}개")
    print(f"  - 엘리베이터: {len(elevator_entrances)}개\n")


if __name__ == "__main__":
    main()
