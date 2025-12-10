import ezdxf
from ezdxf.math import Vec2, Vec3
import math
from collections import deque
import os
from datetime import datetime
import sys


# === 예외 핸들러 ===
def exception_handler(exctype, value, tb):
    print(f"[오류] {exctype.__name__}: {value}")
    import traceback as tb_mod
    tb_mod.print_tb(tb)


sys.excepthook = exception_handler


class StairEscalatorElevatorDetector:
    # ----------------- 계단 기본값 -----------------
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
        """도면 스케일 대략 추정 (가장 긴 계단 라인 기준)"""
        if not lines:
            return 1.0
        longest = max(StairEscalatorElevatorDetector.get_length(l) for l in lines)
        # 10000(10m 정도)을 기준으로 스케일 추정
        return longest / 10000.0

    @staticmethod
    def apply_scale():
        s = StairEscalatorElevatorDetector.SCALE
        StairEscalatorElevatorDetector.NEIGHBOR_DISTANCE = (
            StairEscalatorElevatorDetector.ORIGINAL_NEIGHBOR_DISTANCE * s
        )
        StairEscalatorElevatorDetector.CLUSTER_DISTANCE = (
            StairEscalatorElevatorDetector.ORIGINAL_CLUSTER_DISTANCE * s
        )

    @staticmethod
    def are_parallel(line1, line2, tol_deg=5.0):
        d1 = StairEscalatorElevatorDetector.get_direction(line1)
        d2 = StairEscalatorElevatorDetector.get_direction(line2)
        return abs(d1.dot(d2)) > math.cos(math.radians(tol_deg))

    @staticmethod
    def is_perpendicular(line, dir_ref, tol_deg=15.0):
        d = StairEscalatorElevatorDetector.get_direction(line)
        dot = d.dot(dir_ref)
        # 90 ± tol_deg 안에 들어오면 직교로 본다
        return abs(dot) < math.cos(math.radians(90 - tol_deg))

    # ============================================================
    # 계단 검출
    # ============================================================
    @staticmethod
    def are_close(line1, line2):
        m1 = StairEscalatorElevatorDetector.get_midpoint(line1)
        m2 = StairEscalatorElevatorDetector.get_midpoint(line2)
        d = StairEscalatorElevatorDetector.get_direction(line1)
        perp = Vec2(-d.y, d.x)
        diff = m2 - m1
        return abs(diff.dot(perp)) < StairEscalatorElevatorDetector.NEIGHBOR_DISTANCE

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
                    if (StairEscalatorElevatorDetector.are_parallel(cur, other)
                            and StairEscalatorElevatorDetector.are_close(cur, other)):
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
                continue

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
                    if m1.distance(StairEscalatorElevatorDetector.get_midpoint(other)) < \
                            StairEscalatorElevatorDetector.NEIGHBOR_DISTANCE * 5:
                        sub.append(other)
                        used.add(j)

                if len(sub) >= StairEscalatorElevatorDetector.MIN_LINES_IN_STAIR:
                    result.append(sub)

        return result

    @staticmethod
    def get_center(group):
        xs = ys = n = 0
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

                    if c1.distance(c2) < StairEscalatorElevatorDetector.CLUSTER_DISTANCE:
                        set_group.append(g2)
                        used.add(j)
                        q.append(j)

            clusters.append(set_group)

        return clusters

    # ============================================================
    # 에스컬레이터 검출 : 레일 2개 짝 + 단일 레일
    # ============================================================

    @staticmethod
    def cluster_escalator_centers(points):
        """
        에스컬레이터는 서로 가까워도 '별개의 장비'일 가능성이 높음.
        너무 aggressive하게 합치지 않고,
        1500mm 이상 떨어져 있어야 다른 에스컬레이터라고 판단.
        points: [(Vec2, steps_list), ...] 형태의 리스트
        반환: [(center_x, center_y, all_steps), ...] - center와 발판 리스트 포함
        """
        if not points:
            return []

        # 기준: 최소 분리 거리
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
                    # 같은 에스컬레이터로 취급
                    used[j] = True
                    cluster.append(points[j])

            # 1개의 에스컬레이터 center는 중점으로 계산
            sx = sum(p[0].x for p in cluster) / len(cluster)
            sy = sum(p[0].y for p in cluster) / len(cluster)

            # 모든 발판 합치기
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
        에스컬레이터를 '레일 2개 + 다수의 발판' 패턴으로 검출.
        여러 레일 조합에서 중복 center가 생길 수 있으므로,
        일단 center들을 전부 모아서 나중에 한 번 더 클러스터링한다.
        반환: (pair_centers, detected_lines) - center 리스트와 검출된 라인들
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
        detected_lines = []  # 에스컬레이터로 검출된 라인들 저장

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
                matched_steps = []  # 이 레일쌍에 매칭된 발판들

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
                    # center와 발판 정보를 함께 저장 (tuple로)
                    pair_centers.append((Vec2(cx, cy), matched_steps))
                    # 레일 2개와 발판들 추가
                    detected_lines.extend([r1, r2] + matched_steps)

        print(f"[ESC] 레일쌍 기반 center 후보 수: {len(pair_centers)}")
        return pair_centers, detected_lines

    @staticmethod
    def detect_escalator_single(all_lines):
        """
        짝이 없는 단일 레일도 에스컬레이터일 수 있으므로
        레일 하나만 보고도 발판 패턴이 있으면 center를 추가로 검출.
        반환: (single_centers, detected_lines) - center 리스트와 검출된 라인들
        """
        s = StairEscalatorElevatorDetector.SCALE or 1.0

        RAIL_MIN_LEN = 2000 * s
        STEP_MIN_LEN = 80 * s
        STEP_MAX_LEN = 600 * s
        MIN_STEPS = 6
        # 단일 레일 주변 search margin
        MARGIN = 300 * s

        rails = StairEscalatorElevatorDetector.get_rail_candidates(all_lines, RAIL_MIN_LEN)
        single_centers = []
        detected_lines = []  # 에스컬레이터로 검출된 라인들 저장

        for rail in rails:
            rail_dir = StairEscalatorElevatorDetector.get_direction(rail)
            step_count = 0
            matched_steps = []  # 이 레일에 매칭된 발판들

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
                # center와 발판 정보를 함께 저장 (tuple로)
                single_centers.append((Vec2(mid.x, mid.y), matched_steps))
                # 레일과 발판들 추가
                detected_lines.extend([rail] + matched_steps)

        print(f"[ESC] 단일 레일 기반 center 후보 수: {len(single_centers)}")
        return single_centers, detected_lines

    # ============================================================
    # 엘레베이터 검출 : X자 패턴 + 사각형 입구
    # ============================================================
    @staticmethod
    def detect_elevator_entrance(all_lines, scale):
        """
        AA-STXS 레이어에서 X자 패턴을 찾고,
        그 주변 사각형에서 입구(밖으로 벌어진 면)를 검출
        반환: [(entrance_x, entrance_y, box_lines), ...]
        """
        s = scale or 1.0

        # X자를 구성하는 대각선 찾기 (45도 근처)
        x_lines = []
        for ln in all_lines:
            if not hasattr(ln.dxf, 'layer') or 'STXS' not in ln.dxf.layer.upper():
                continue

            # 대각선 각도 체크 (30~60도 범위)
            dx = ln.dxf.end.x - ln.dxf.start.x
            dy = ln.dxf.end.y - ln.dxf.start.y

            if abs(dx) < 1e-6:
                continue

            angle = abs(math.degrees(math.atan(dy / dx)))

            # 대각선 (30~60도)
            if 30 <= angle <= 60:
                x_lines.append(ln)

        # X자 찾기: 두 대각선이 교차하는 지점
        x_centers = []
        checked = set()

        for i, line1 in enumerate(x_lines):
            for j, line2 in enumerate(x_lines):
                if i >= j or (i, j) in checked:
                    continue

                checked.add((i, j))

                # 두 선분이 교차하는지 확인
                intersection = StairEscalatorElevatorDetector.line_intersection(line1, line2)
                if intersection:
                    x, y = intersection
                    # X자 중심 주변에서 사각형 찾기
                    result = StairEscalatorElevatorDetector.find_elevator_entrance(
                        Vec2(x, y), all_lines, s
                    )
                    if result:
                        entrance, box_lines = result
                        x_centers.append((entrance[0], entrance[1], box_lines))

        return x_centers

    @staticmethod
    def line_intersection(line1, line2):
        """두 선분의 교점 계산"""
        x1, y1 = line1.dxf.start.x, line1.dxf.start.y
        x2, y2 = line1.dxf.end.x, line1.dxf.end.y
        x3, y3 = line2.dxf.start.x, line2.dxf.start.y
        x4, y4 = line2.dxf.end.x, line2.dxf.end.y

        denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
        if abs(denom) < 1e-6:
            return None

        t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / denom
        u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / denom

        if 0 <= t <= 1 and 0 <= u <= 1:
            x = x1 + t * (x2 - x1)
            y = y1 + t * (y2 - y1)
            return (x, y)

        return None

    @staticmethod
    def find_elevator_entrance(center, all_lines, scale):
        """
        X자 중심 주변에서 가장 가까운 2겹의 사각형 박스만 찾음
        반환: ((entrance_x, entrance_y), box_lines) 또는 None
        """
        SEARCH_RADIUS = 3000 * scale

        # X자 중심 주변의 수평/수직 선분들 분류
        horizontal_lines = []  # 수평선
        vertical_lines = []    # 수직선

        for ln in all_lines:
            if ln.dxftype() != "LINE":
                continue

            # X자 중심과의 거리 체크
            start = Vec2(ln.dxf.start.x, ln.dxf.start.y)
            end = Vec2(ln.dxf.end.x, ln.dxf.end.y)

            if center.distance(start) > SEARCH_RADIUS and center.distance(end) > SEARCH_RADIUS:
                continue

            # 수평 또는 수직 선분인지 체크
            dx = abs(ln.dxf.end.x - ln.dxf.start.x)
            dy = abs(ln.dxf.end.y - ln.dxf.start.y)

            line_mid = StairEscalatorElevatorDetector.get_midpoint(ln)
            dist_to_center = center.distance(line_mid)

            # 수평선
            if dx > dy * 2:
                horizontal_lines.append((dist_to_center, ln))
            # 수직선
            elif dy > dx * 2:
                vertical_lines.append((dist_to_center, ln))

        # 거리 순으로 정렬
        horizontal_lines.sort(key=lambda x: x[0])
        vertical_lines.sort(key=lambda x: x[0])

        # 각 방향에서 가장 가까운 2개씩만 선택 (2겹)
        box_lines = []
        box_lines.extend([ln for _, ln in horizontal_lines[:4]])  # 상하 각 2개씩
        box_lines.extend([ln for _, ln in vertical_lines[:4]])    # 좌우 각 2개씩

        if len(box_lines) < 4:
            return None

        # 입구 표시: X자 중심점을 그대로 사용
        return ((center.x, center.y), box_lines)

    @staticmethod
    def cluster_points(points, merge_dist):
        """
        center 후보 포인트들을 거리 기준으로 클러스터링해서
        중복 center를 하나로 합친다.
        """
        if not points:
            return []

        used = [False] * len(points)
        clusters = []

        for i in range(len(points)):
            if used[i]:
                continue
            cluster_pts = [points[i]]
            used[i] = True
            q = deque([i])

            while q:
                idx = q.popleft()
                p = points[idx]
                for j in range(len(points)):
                    if used[j]:
                        continue
                    if p.distance(points[j]) <= merge_dist:
                        used[j] = True
                        cluster_pts.append(points[j])
                        q.append(j)

            # 클러스터 평균값을 최종 center로 사용
            sx = sum(p.x for p in cluster_pts)
            sy = sum(p.y for p in cluster_pts)
            cx = sx / len(cluster_pts)
            cy = sy / len(cluster_pts)
            clusters.append((cx, cy))

        return clusters


def ray_segment_intersection(origin, direction, seg_start, seg_end, max_dist):
    """
    Ray-segment intersection 계산.
    origin: (x, y) ray 시작점
    direction: (dx, dy) ray 방향 (정규화된 벡터)
    seg_start, seg_end: (x, y) 선분의 양 끝점
    max_dist: ray의 최대 길이

    Returns: (hit_x, hit_y, distance) or None
    """
    ox, oy = origin
    dx, dy = direction
    x1, y1 = seg_start
    x2, y2 = seg_end

    # 선분 벡터
    sx, sy = x2 - x1, y2 - y1

    # ray와 선분의 교차 계산 (parametric form)
    # ray: P = origin + t * direction (t >= 0)
    # segment: Q = seg_start + u * (seg_end - seg_start) (0 <= u <= 1)

    denom = dx * sy - dy * sx
    if abs(denom) < 1e-10:
        # 평행하거나 일치
        return None

    # t = ((x1 - ox) * sy - (y1 - oy) * sx) / denom
    t = ((x1 - ox) * sy - (y1 - oy) * sx) / denom

    if t < 0 or t > max_dist:
        # ray 범위를 벗어남
        return None

    # u = ((x1 - ox) * dy - (y1 - oy) * dx) / denom
    u = ((x1 - ox) * dy - (y1 - oy) * dx) / denom

    if u < 0 or u > 1:
        # 선분 범위를 벗어남
        return None

    # 교점
    hit_x = ox + t * dx
    hit_y = oy + t * dy

    return (hit_x, hit_y, t)


def find_escalator_start_point(center, all_lines, scale):
    """
    에스컬레이터 중심(center)에서 360도로 ray를 쏴서
    가장 가까운 벽을 찾고, 그 방향으로 일정 거리 이동한 지점을 반환.
    """
    cx, cy = center.x, center.y
    s = scale or 1.0

    angles = [i for i in range(0, 360, 10)]   # 10도 단위 스캔
    max_dist = 8000 * s                       # ray 길이
    min_wall_len = 1200 * s                   # 벽으로 인정할 최소 길이
    best_dist = None
    best_dir = None

    for ang in angles:
        rad = math.radians(ang)
        dx, dy = math.cos(rad), math.sin(rad)

        # 이 방향의 가장 가까운 벽까지 거리 찾기
        nearest = None

        for ln in all_lines:
            if ln.dxftype() != "LINE":
                continue

            # 길이가 짧은 선(문양, 단순 패턴)은 벽으로 보지 않음
            L = StairEscalatorElevatorDetector.get_length(ln)
            if L < min_wall_len:
                continue

            x1, y1 = ln.dxf.start.x, ln.dxf.start.y
            x2, y2 = ln.dxf.end.x, ln.dxf.end.y

            hit = ray_segment_intersection((cx, cy), (dx, dy), (x1, y1), (x2, y2), max_dist)

            if hit is None:
                continue

            _, _, dist = hit

            if nearest is None or dist < nearest:
                nearest = dist

        # 이 방향이 지금까지 중 가장 가까운 벽이면 저장
        if nearest is not None:
            if best_dist is None or nearest < best_dist:
                best_dist = nearest
                best_dir = Vec2(dx, dy)

    # 그래도 못 찾으면 center 반환
    if best_dir is None:
        return center

    # 시작점 = 가장 가까운 벽 방향으로 300~400mm 이동
    move_dist = 400 * s
    sx = cx + best_dir.x * move_dist
    sy = cy + best_dir.y * move_dist

    return Vec2(sx, sy)


# ================== main ==================
def main():
    input_file = r"C:\Users\yujinjo\cad\B1F _2_filtered_no_lin3.dxf"
    output_dir = r"C:\Users\yujinjo\cad\suwon_station_output"
    os.makedirs(output_dir, exist_ok=True)

    doc = ezdxf.readfile(input_file)
    msp = doc.modelspace()

    # --- 계단에 사용할 레이어 ---
    stair_layers = ["AA-MKXS-PATT", "AA-PATT-LIN1", "AA-STXM-STRS"]
    ignore_layers = ["AA-MKXS-TEXT", "AA-MKXS-SYMB"]

    stair_lines = [
        e for e in msp
        if e.dxftype() == "LINE"
        and e.dxf.layer.upper() in [x.upper() for x in stair_layers]
        and e.dxf.layer.upper() not in [x.upper() for x in ignore_layers]
    ]

    # 스케일 추정 + 계단 필터 거리 반영
    StairEscalatorElevatorDetector.SCALE = StairEscalatorElevatorDetector.estimate_scale(stair_lines)
    StairEscalatorElevatorDetector.apply_scale()

    print(f"[INFO] SCALE = {StairEscalatorElevatorDetector.SCALE:.3f}")
    print(f"[INFO] NEIGHBOR_DISTANCE = {StairEscalatorElevatorDetector.NEIGHBOR_DISTANCE:.3f}")
    print(f"[INFO] CLUSTER_DISTANCE = {StairEscalatorElevatorDetector.CLUSTER_DISTANCE:.3f}")

    # --- 전체 LINE (에스컬레이터는 레이어 안 가리고 탐색) ---
    all_lines = [e for e in msp if e.dxftype() == "LINE"]

    # =====================================================
    # 에스컬레이터 검출 : 레일쌍 + 단일 레일 → center 후보 모으기
    # =====================================================
    pair_centers, pair_lines = StairEscalatorElevatorDetector.detect_escalator_pairs(all_lines)
    single_centers, single_lines = StairEscalatorElevatorDetector.detect_escalator_single(all_lines)

    all_centers_vec2 = pair_centers + single_centers
    all_detected_lines = pair_lines + single_lines  # 에스컬레이터로 검출된 모든 라인

    # center 후보가 여러 개 겹치므로, 일정 거리 이내는 하나로 합침
    s = StairEscalatorElevatorDetector.SCALE or 1.0
    MERGE_DIST = 1000 * s   # 스케일에 따라 조정 (너무 많이 합쳐지면 줄이고, 너무 많이 찍히면 늘리기)

    esc_data = StairEscalatorElevatorDetector.cluster_escalator_centers(all_centers_vec2)
    print(f"[ESC] 최종 에스컬레이터 개수(중복 제거 후): {len(esc_data)}")

    # =====================================================
    # 계단 검출
    # =====================================================
    groups = StairEscalatorElevatorDetector.find_parallel_groups(stair_lines)
    groups = StairEscalatorElevatorDetector.split_large_groups(groups)
    clusters = StairEscalatorElevatorDetector.cluster_groups(groups)
    print(f"[STAIR] 그룹: {len(groups)}개, 클러스터: {len(clusters)}개")

    # =====================================================
    # 엘레베이터 검출
    # =====================================================
    elevator_entrances = StairEscalatorElevatorDetector.detect_elevator_entrance(
        all_lines, StairEscalatorElevatorDetector.SCALE
    )
    print(f"[ELEV] 엘레베이터 입구: {len(elevator_entrances)}개")

    # 엘레베이터 데이터를 입구 좌표와 사각형 선분으로 분리
    elevator_entrance_points = [(ex, ey) for ex, ey, _ in elevator_entrances]
    elevator_boxes = [box_lines for _, _, box_lines in elevator_entrances]

    # =====================================================
    # 엘레베이터 근처 에스컬레이터 제거 (오탐지 필터)
    # =====================================================
    # 엘레베이터와 너무 가까운 에스컬레이터는 오탐지로 제거
    MIN_DISTANCE_ELEV_ESC = 2000 * (StairEscalatorElevatorDetector.SCALE or 1.0)
    filtered_esc_data = []

    for cx, cy, steps in esc_data:
        too_close = False
        for ex, ey in elevator_entrance_points:
            dist = math.sqrt((cx - ex) ** 2 + (cy - ey) ** 2)
            if dist < MIN_DISTANCE_ELEV_ESC:
                too_close = True
                break

        if not too_close:
            filtered_esc_data.append((cx, cy, steps))

    removed_count = len(esc_data) - len(filtered_esc_data)
    esc_data = filtered_esc_data
    print(f"[ESC] 엘레베이터 근처 에스컬레이터 {removed_count}개 제거, 최종: {len(esc_data)}개")

    # --- 기존 CIRCLE/POINT 삭제 (ENTRANCE/ESCALATOR/ELEVATOR 레이어) ---
    for e in list(msp):
        if e.dxftype() in ("POINT", "CIRCLE") and e.dxf.layer in ["ENTRANCE_MARKS", "ESCALATOR_MARKS", "ELEVATOR_MARKS"]:
            msp.delete_entity(e)
        # 이전에 생성된 ESCALATOR_DETECTED, ELEVATOR_BOX 레이어의 LINE도 삭제
        if e.dxftype() == "LINE" and e.dxf.layer in ["ESCALATOR_DETECTED", "ELEVATOR_BOX"]:
            msp.delete_entity(e)

    # --- 레이어 없으면 생성 ---
    if "ENTRANCE_MARKS" not in doc.layers:
        doc.layers.add("ENTRANCE_MARKS", color=1)  # 빨강 (계단)
    if "ESCALATOR_MARKS" not in doc.layers:
        doc.layers.add("ESCALATOR_MARKS", color=5)  # 파랑 (에스컬레이터)
    if "ELEVATOR_MARKS" not in doc.layers:
        doc.layers.add("ELEVATOR_MARKS", color=2)  # 노란색 (엘레베이터)
    if "ELEVATOR_BOX" not in doc.layers:
        doc.layers.add("ELEVATOR_BOX", color=2)  # 노란색 (엘레베이터 사각형)
    if "ESCALATOR_DETECTED" not in doc.layers:
        doc.layers.add("ESCALATOR_DETECTED", color=5)  # 파랑 (검출된 에스컬레이터 라인들)

    # --- 에스컬레이터로 검출된 라인들을 파란색으로 복사 (제거됨) ---
    # print(f"[ESC] 검출된 라인 개수: {len(all_detected_lines)}")
    # for line in all_detected_lines:
    #     # 원본 라인을 복사해서 ESCALATOR_DETECTED 레이어에 추가
    #     msp.add_line(
    #         (line.dxf.start.x, line.dxf.start.y),
    #         (line.dxf.end.x, line.dxf.end.y),
    #         dxfattribs={"layer": "ESCALATOR_DETECTED", "color": 5}
    #     )

    # --- 에스컬레이터 표시: POINT (발판 위에 점 표시) ---
    for cx, cy, steps in esc_data:
        # 발판들의 중점에 점 표시 (10개마다 하나씩만 샘플링해서 중복 줄이기)
        step_sample = steps[::10] if len(steps) > 10 else steps

        for step in step_sample:
            mid = StairEscalatorElevatorDetector.get_midpoint(step)
            msp.add_point((mid.x, mid.y, 0.0), dxfattribs={"layer": "ESCALATOR_MARKS", "color": 5})

    # --- 계단 중심 표시: POINT ---
    for c in clusters:
        lines = [l for g in c for l in g]
        pt = StairEscalatorElevatorDetector.get_center(lines)
        msp.add_point((pt.x, pt.y, 0.0), dxfattribs={"layer": "ENTRANCE_MARKS", "color": 1})

    # --- 엘레베이터 입구 표시: POINT (노란색) ---
    for ex, ey in elevator_entrance_points:
        msp.add_point((ex, ey, 0.0), dxfattribs={"layer": "ELEVATOR_MARKS", "color": 2})

    # --- 엘레베이터 사각형 표시: LINE (노란색) ---
    for box_lines in elevator_boxes:
        for line in box_lines:
            msp.add_line(
                (line.dxf.start.x, line.dxf.start.y),
                (line.dxf.end.x, line.dxf.end.y),
                dxfattribs={"layer": "ELEVATOR_BOX", "color": 2}
            )

    # --- 저장 ---
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = os.path.join(output_dir, f"auto_detect_final_{timestamp}.dxf")
    doc.saveas(out_path)
    print("[OK] 저장 완료:", out_path)


if __name__ == "__main__":
    main()
