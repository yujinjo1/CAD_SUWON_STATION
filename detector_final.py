import ezdxf
from ezdxf.math import Vec2, Vec3
import math
from collections import deque
from datetime import datetime
import os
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

    MIN_LINES_IN_STAIR = 6  # 작은 계단도 인식하도록 15에서 6으로 감소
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
        scale = longest / 10000.0
        # 최소 스케일 0.003으로 설정 (NEIGHBOR_DISTANCE 최소 1.8 보장)
        return max(scale, 0.003)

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
    # 에스컬레이터 검출 : 레일 2개 짝 + 단일 레일 (새 알고리즘)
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
            ln
            for ln in all_lines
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

        RAIL_MIN_LEN = 3000 * s
        STEP_MIN_LEN = 80 * s
        STEP_MAX_LEN = 600 * s
        MIN_STEPS = 6
        MIN_RAIL_GAP = 300 * s
        MAX_RAIL_GAP = 1500 * s

        rails = StairEscalatorElevatorDetector.get_rail_candidates(
            all_lines, RAIL_MIN_LEN
        )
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

                    if not StairEscalatorElevatorDetector.is_perpendicular(
                        h, rail_dir
                    ):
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

        RAIL_MIN_LEN = 3000 * s
        STEP_MIN_LEN = 300 * s
        STEP_MAX_LEN = 900 * s
        MIN_STEPS = 6
        # 단일 레일 주변 search margin
        MARGIN = 300 * s

        rails = StairEscalatorElevatorDetector.get_rail_candidates(
            all_lines, RAIL_MIN_LEN
        )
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

                if not StairEscalatorElevatorDetector.is_perpendicular(
                    h, rail_dir
                ):
                    continue

                m = StairEscalatorElevatorDetector.get_midpoint(h)

                if (
                    rx_min - MARGIN
                    <= m.x
                    <= rx_max + MARGIN
                    and ry_min - MARGIN
                    <= m.y
                    <= ry_max + MARGIN
                ):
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
    # 에스컬레이터 검출: 1.005 길이 발판 기반
    # ============================================================
    @staticmethod
    def detect_escalator_by_step_length(all_lines):
        """
        길이가 0.73 또는 1.005인 선분들이 평행하게 6개 이상 있으면
        에스컬레이터로 인식하고 중심점 표시
        반환: (centers, detected_lines)
          - centers: [(Vec2(center_x, center_y), steps_list), ...]
        """
        TARGET_LENGTHS = [0.73, 1.005]  # 두 가지 발판 길이
        LENGTH_TOL = 0.03  # ±0.03 허용
        MIN_STEPS = 6  # 최소 발판 개수 (평행하게 6개)
        CLUSTER_DIST = 1200  # 클러스터링 거리 (mm) - 더 작게
        PARALLEL_TOL_DEG = 15.0  # 평행 허용 각도 (도)

        # 0.73 또는 1.005 길이의 선분 찾기
        step_lines = []
        for ln in all_lines:
            L = StairEscalatorElevatorDetector.get_length(ln)
            for target in TARGET_LENGTHS:
                if abs(L - target) <= LENGTH_TOL:
                    step_lines.append(ln)
                    break

        print(f"[ESC STEP] 발판 후보 선분 수 (0.73 or 1.005): {len(step_lines)}개")

        if len(step_lines) < MIN_STEPS:
            return [], []

        # BFS로 평행 발판 그룹 찾기 (간단한 방식으로 복원)
        groups = []
        visited = set()

        for i, base in enumerate(step_lines):
            if i in visited:
                continue

            # BFS로 평행하고 가까운 발판 찾기
            group = [base]
            visited.add(i)
            queue = deque([i])

            while queue:
                current_idx = queue.popleft()
                current_line = step_lines[current_idx]
                current_dir = StairEscalatorElevatorDetector.get_direction(current_line)
                current_mid = StairEscalatorElevatorDetector.get_midpoint(current_line)

                for j, other in enumerate(step_lines):
                    if j in visited:
                        continue

                    # 평행한지 확인
                    other_dir = StairEscalatorElevatorDetector.get_direction(other)
                    dot = abs(current_dir.dot(other_dir))
                    if dot > math.cos(math.radians(PARALLEL_TOL_DEG)):
                        # 거리도 가까운지 확인
                        other_mid = StairEscalatorElevatorDetector.get_midpoint(other)
                        if current_mid.distance(other_mid) < CLUSTER_DIST:
                            group.append(other)
                            visited.add(j)
                            queue.append(j)

            # 평행한 발판이 6개 이상이면 그룹에 추가
            if len(group) >= MIN_STEPS:
                groups.append(group)

        print(f"[ESC STEP] 평행 발판 그룹 수: {len(groups)}개")

        # 큰 그룹은 여러 개의 에스컬레이터로 분할
        final_groups = []
        for group in groups:
            if len(group) <= 10:
                # 작은 그룹은 그대로 사용
                final_groups.append(group)
            else:
                # 큰 그룹은 위치 기반으로 세분화
                print(f"[ESC STEP] 큰 그룹({len(group)}개 발판)을 세분화 중...")
                subgroups = StairEscalatorElevatorDetector._split_large_step_group(group, MIN_STEPS)
                print(f"[ESC STEP] → {len(subgroups)}개의 서브그룹으로 분할됨")
                final_groups.extend(subgroups)

        print(f"[ESC STEP] 세분화 후 에스컬레이터 그룹 수: {len(final_groups)}개")

        # 각 발판 선분의 중점에 마크 표시 (그룹의 중심점이 아님!)
        centers = []
        detected_lines = []
        all_marked_steps = set()

        for idx, group in enumerate(final_groups):
            print(f"[ESC STEP {idx+1}] 에스컬레이터 그룹: 평행 발판={len(group)}개")

            # 이 그룹의 각 발판 선분 위에 점 표시
            for step in group:
                if id(step) not in all_marked_steps:  # 중복 방지
                    mid = StairEscalatorElevatorDetector.get_midpoint(step)
                    # 각 발판의 중점을 마크 위치로 추가
                    centers.append((mid, [step]))  # 각 발판마다 개별 center
                    detected_lines.append(step)
                    all_marked_steps.add(id(step))
                    print(f"  - 발판 위치: ({mid.x:.2f}, {mid.y:.2f})")

        print(f"[ESC STEP] 총 {len(centers)}개의 발판에 표시됨")

        return centers, detected_lines

    @staticmethod
    def _split_large_step_group(group, min_size=6):
        """큰 발판 그룹을 여러 개의 작은 그룹으로 분할 (BFS 방식)"""
        SUB_CLUSTER_DIST = 600  # 더 작은 클러스터링 거리 (0.6m)

        subgroups = []
        used = [False] * len(group)

        for i in range(len(group)):
            if used[i]:
                continue

            # BFS로 인접한 발판 찾기
            subgroup = [group[i]]
            used[i] = True
            queue = deque([i])

            while queue:
                current_idx = queue.popleft()
                mid_current = StairEscalatorElevatorDetector.get_midpoint(group[current_idx])

                for j in range(len(group)):
                    if used[j]:
                        continue

                    mid_j = StairEscalatorElevatorDetector.get_midpoint(group[j])
                    if mid_current.distance(mid_j) < SUB_CLUSTER_DIST:
                        subgroup.append(group[j])
                        used[j] = True
                        queue.append(j)

            if len(subgroup) >= min_size:
                subgroups.append(subgroup)

        return subgroups

    # ============================================================
    # 에스컬레이터 유틸 (기존 파란색 알고리즘: 수직/수평 + 가로선 계단판)
    # → center + steps 형태로 반환하도록 수정
    # ============================================================
    @staticmethod
    def filter_vertical(lines):
        vertical = []
        for line in lines:
            d = StairEscalatorElevatorDetector.get_direction(line)
            if abs(d.y) > abs(d.x):
                angle = math.atan2(abs(d.x), abs(d.y))
                if angle < math.radians(5):
                    vertical.append(line)
        return vertical

    @staticmethod
    def filter_horizontal(lines):
        horizontal = []
        for line in lines:
            d = StairEscalatorElevatorDetector.get_direction(line)
            if abs(d.x) > abs(d.y):
                angle = math.atan2(abs(d.y), abs(d.x))
                if angle < math.radians(5):
                    horizontal.append(line)
        return horizontal

    @staticmethod
    def cluster_parallel_vertical(lines, dist_tol=50):
        if not lines:
            return []
        sorted_lines = sorted(
            lines, key=lambda l: (l.dxf.start.x + l.dxf.end.x) / 2
        )
        clusters = []
        current_cluster = [sorted_lines[0]]
        cluster_start_x = (
            sorted_lines[0].dxf.start.x + sorted_lines[0].dxf.end.x
        ) / 2

        for i in range(1, len(sorted_lines)):
            curr_x = (sorted_lines[i].dxf.start.x + sorted_lines[i].dxf.end.x) / 2
            if abs(curr_x - cluster_start_x) <= dist_tol:
                current_cluster.append(sorted_lines[i])
            else:
                clusters.append(current_cluster)
                current_cluster = [sorted_lines[i]]
                cluster_start_x = curr_x

        clusters.append(current_cluster)
        return clusters

    @staticmethod
    def find_rail_pairs(v_groups):
        pairs = []
        for i in range(len(v_groups)):
            for j in range(i + 1, len(v_groups)):
                left = v_groups[i]
                right = v_groups[j]
                left_len = sum(
                    StairEscalatorElevatorDetector.get_length(l) for l in left
                ) / len(left)
                right_len = sum(
                    StairEscalatorElevatorDetector.get_length(l) for l in right
                ) / len(right)
                ratio = min(left_len, right_len) / max(left_len, right_len)
                if ratio > 0.8:
                    pairs.append((left, right))
        return pairs

    @staticmethod
    def is_aspect_ratio_tall(left, right, min_ratio=1.3):
        all_lines = left + right
        all_xs = []
        all_ys = []
        for l in all_lines:
            all_xs.extend([l.dxf.start.x, l.dxf.end.x])
            all_ys.extend([l.dxf.start.y, l.dxf.end.y])
        width = max(all_xs) - min(all_xs)
        height = max(all_ys) - min(all_ys)
        if width < 1 or height < 1:
            return False
        ratio = max(height, width) / min(height, width)
        return ratio >= min_ratio

    @staticmethod
    def detect_escalator_legacy(all_lines):
        """
        예전 '파란색' 에스컬레이터 추출 알고리즘을
        center + steps 형태로 리턴하도록 변형.
        반환: (centers, detected_lines)
          - centers: [(Vec2(center_x, center_y), steps_list), ...]
        """
        vertical = StairEscalatorElevatorDetector.filter_vertical(all_lines)
        horizontal = StairEscalatorElevatorDetector.filter_horizontal(all_lines)

        print(
            f"[ESC LEGACY] 수직 라인: {len(vertical)}개, 수평 라인: {len(horizontal)}개"
        )

        v_groups = StairEscalatorElevatorDetector.cluster_parallel_vertical(
            vertical, dist_tol=50
        )
        print(f"[ESC LEGACY] 수직 그룹: {len(v_groups)}개")

        rail_pairs = StairEscalatorElevatorDetector.find_rail_pairs(v_groups)
        print(f"[ESC LEGACY] 레일 쌍: {len(rail_pairs)}개")

        centers = []
        detected_lines = []

        for idx, (left, right) in enumerate(rail_pairs):
            # bounding box
            left_xs = [l.dxf.start.x for l in left] + [l.dxf.end.x for l in left]
            right_xs = [l.dxf.start.x for l in right] + [l.dxf.end.x for l in right]
            left_x = sum(left_xs) / len(left_xs)
            right_x = sum(right_xs) / len(right_xs)
            x_min, x_max = min(left_x, right_x), max(left_x, right_x)

            all_ys = []
            for l in left + right:
                all_ys.extend([l.dxf.start.y, l.dxf.end.y])
            y_min, y_max = min(all_ys), max(all_ys)

            # 이 영역 안에 있는 수평선(발판) 모으기
            steps = []
            for h in horizontal:
                h_x_min = min(h.dxf.start.x, h.dxf.end.x)
                h_x_max = max(h.dxf.start.x, h.dxf.end.x)
                h_y = (h.dxf.start.y + h.dxf.end.y) / 2
                h_center_x = (h_x_min + h_x_max) / 2
                if x_min <= h_center_x <= x_max and y_min <= h_y <= y_max:
                    steps.append(h)

            cross = len(steps)
            is_tall = StairEscalatorElevatorDetector.is_aspect_ratio_tall(
                left, right
            )

            all_lines_tmp = left + right
            all_xs = [
                p
                for l in all_lines_tmp
                for p in [l.dxf.start.x, l.dxf.end.x]
            ]
            all_ys = [
                p
                for l in all_lines_tmp
                for p in [l.dxf.start.y, l.dxf.end.y]
            ]
            width = max(all_xs) - min(all_xs)
            height = max(all_ys) - min(all_ys)
            ratio = height / width if width > 0 else 0

            print(
                f"[ESC LEGACY] 쌍 {idx}: 발판={cross}개, 종횡비={ratio:.2f}, OK={is_tall}"
            )

            # 예전 로직: 가로선 6개 이상 + 세로로 긴 구조만 에스컬레이터
            if cross >= 6 and is_tall:
                center_x = sum(all_xs) / len(all_xs)
                center_y = sum(all_ys) / len(all_ys)
                centers.append((Vec2(center_x, center_y), steps))
                detected_lines.extend(left + right + steps)

        print(f"[ESC LEGACY] 최종 에스컬레이터 후보 수: {len(centers)}")
        return centers, detected_lines

    # ============================================================
    # 엘리베이터 추가 패턴 : 0.04 길이 선 + X자 인접 구조
    # ============================================================
    @staticmethod
    def detect_elevator_by_short_line(all_lines, scale):
        """
        길이 0.04mm 선이 X자 구조에 수직이며 2mm 이내면 → 엘리베이터 취급
        반환: [(x, y)]
        """
        SHORT_LEN = 0.04 * scale
        LEN_TOL = 0.01 * scale
        NEAR_DIST = 2.0 * scale

        # ---- 1. 0.04 길이의 짧은 선 찾기 ----
        short_lines = []
        for ln in all_lines:
            if ln.dxftype() != "LINE":
                continue
            L = StairEscalatorElevatorDetector.get_length(ln)
            if abs(L - SHORT_LEN) <= LEN_TOL:
                short_lines.append(ln)

        if not short_lines:
            return []

        # ---- 2. 모든 선에서 X자 구조 찾아두기 ----
        x_centers = []
        for i in range(len(all_lines)):
            ln1 = all_lines[i]
            for j in range(i + 1, len(all_lines)):
                ln2 = all_lines[j]

                # 교차 여부 확인
                inter = StairEscalatorElevatorDetector.line_intersection(ln1, ln2)
                if inter:
                    x_centers.append((Vec2(inter[0], inter[1]), ln1, ln2))

        results = []

        # ---- 3. 짧은 선이 X자 중심 근처 + 수직인지 확인 ----
        for sl in short_lines:
            s_mid = StairEscalatorElevatorDetector.get_midpoint(sl)
            s_dir = StairEscalatorElevatorDetector.get_direction(sl)

            for xc, l1, l2 in x_centers:
                if s_mid.distance(xc) > NEAR_DIST:
                    continue

                # 짧은 선이 X자 양 대각선 중 하나와 직교면 OK
                d1 = StairEscalatorElevatorDetector.get_direction(l1)
                d2 = StairEscalatorElevatorDetector.get_direction(l2)

                dot1 = abs(s_dir.dot(d1))
                dot2 = abs(s_dir.dot(d2))

                # 90도 ±15도 범위 → dot값이 매우 작으면 직교
                if dot1 < 0.26 or dot2 < 0.26:
                    results.append((xc.x, xc.y))
                    break

        return results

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
            if not hasattr(ln.dxf, "layer") or "STXS" not in ln.dxf.layer.upper():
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
                intersection = StairEscalatorElevatorDetector.line_intersection(
                    line1, line2
                )
                if intersection:
                    x, y = intersection
                    # X자 중심 주변에서 사각형 찾기
                    result = StairEscalatorElevatorDetector.find_elevator_entrance(
                        Vec2(x, y), all_lines, s
                    )
                    if result:
                        entrance, box_lines = result
                        # === 출입구 방향 자동 탐색 (Ray Casting) ===
                        auto_pt = find_escalator_start_point(
                            Vec2(x, y), all_lines, s
                        )
                        entrance = (auto_pt.x, auto_pt.y)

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
        u = -(
            (x1 - x2) * (y1 - y3)
            - (y1 - y2) * (x1 - x3)
        ) / denom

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
        vertical_lines = []  # 수직선

        for ln in all_lines:
            if ln.dxftype() != "LINE":
                continue

            # X자 중심과의 거리 체크
            start = Vec2(ln.dxf.start.x, ln.dxf.start.y)
            end = Vec2(ln.dxf.end.x, ln.dxf.end.y)

            if center.distance(start) > SEARCH_RADIUS and center.distance(
                end
            ) > SEARCH_RADIUS:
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
        box_lines.extend([ln for _, ln in vertical_lines[:4]])  # 좌우 각 2개씩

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

    @staticmethod
    def get_edge_line_center(lines, target_point=None):
        """
        계단 군집에서 제일 끝 선분의 중심을 반환
        계단 방향의 수직 방향으로 투영했을 때 가장 끝에 있는 선분을 찾음
        target_point가 주어지면 해당 좌표에 가장 가까운 끝선을 선택
        """
        if not lines:
            return Vec3(0, 0, 0)

        # 첫 번째 선분의 방향을 계단 방향으로 사용
        stair_dir = StairEscalatorElevatorDetector.get_direction(lines[0])
        # 계단 방향의 수직 방향 (이 방향으로 투영)
        perp_dir = Vec2(-stair_dir.y, stair_dir.x)

        # 각 선분의 중점을 수직 방향으로 투영
        projections = []
        for line in lines:
            mid = StairEscalatorElevatorDetector.get_midpoint(line)
            # 수직 방향으로 투영한 값
            proj_value = mid.dot(perp_dir)
            projections.append((proj_value, line))

        # 투영 값이 가장 큰 선분과 가장 작은 선분 찾기
        min_proj_line = min(projections, key=lambda x: x[0])[1]
        max_proj_line = max(projections, key=lambda x: x[0])[1]

        # 두 끝선 중 target_point에 가까운 쪽 선택
        if target_point is not None:
            min_mid = StairEscalatorElevatorDetector.get_midpoint(min_proj_line)
            max_mid = StairEscalatorElevatorDetector.get_midpoint(max_proj_line)

            target_vec = Vec2(target_point[0], target_point[1])
            dist_to_min = min_mid.distance(target_vec)
            dist_to_max = max_mid.distance(target_vec)

            # 가까운 쪽 선택
            edge_line = min_proj_line if dist_to_min < dist_to_max else max_proj_line
        else:
            # target_point가 없으면 첫 번째 끝선 사용
            edge_line = min_proj_line

        edge_mid = StairEscalatorElevatorDetector.get_midpoint(edge_line)
        return Vec3(edge_mid.x, edge_mid.y, 0)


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
    denom = dx * sy - dy * sx
    if abs(denom) < 1e-10:
        # 평행하거나 일치
        return None

    t = ((x1 - ox) * sy - (y1 - oy) * sx) / denom

    if t < 0 or t > max_dist:
        # ray 범위를 벗어남
        return None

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

    angles = [i for i in range(0, 360, 10)]  # 10도 단위 스캔
    max_dist = 8000 * s  # ray 길이
    min_wall_len = 1200 * s  # 벽으로 인정할 최소 길이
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

            hit = ray_segment_intersection(
                (cx, cy), (dx, dy), (x1, y1), (x2, y2), max_dist
            )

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
    # 처리할 파일 리스트 (원하는 파일로 변경 가능)
    input_files = [
        r"C:\Users\yujinjo\cad\FINAL\B1F_12.dxf",
        r"C:\Users\yujinjo\cad\FINAL\B2F_12.dxf",
        r"C:\Users\yujinjo\cad\FINAL\B3F_12.dxf",
        r"C:\Users\yujinjo\cad\FINAL\B4F_12.dxf"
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
        and e.dxf.layer.upper() in [x.upper() for x in stair_layers]
        and e.dxf.layer.upper() not in [x.upper() for x in ignore_layers]
    ]

    # 스케일 추정 + 계단 필터 거리 반영
    StairEscalatorElevatorDetector.SCALE = (
        StairEscalatorElevatorDetector.estimate_scale(stair_lines)
    )
    StairEscalatorElevatorDetector.apply_scale()

    print(f"[INFO] SCALE = {StairEscalatorElevatorDetector.SCALE:.3f}")
    print(
        f"[INFO] NEIGHBOR_DISTANCE = {StairEscalatorElevatorDetector.NEIGHBOR_DISTANCE:.3f}"
    )
    print(
        f"[INFO] CLUSTER_DISTANCE = {StairEscalatorElevatorDetector.CLUSTER_DISTANCE:.3f}"
    )

    # --- 전체 LINE (에스컬레이터/엘리베이터는 레이어 안 가리고 탐색) ---
    all_lines = [e for e in msp if e.dxftype() == "LINE"]

    # =====================================================
    # 에스컬레이터 검출 : (1) 레일쌍 + (2) 단일 레일 + (3) 발판 길이 기반 + (4) 레거시 알고리즘
    # =====================================================
    pair_centers, pair_lines = (
        StairEscalatorElevatorDetector.detect_escalator_pairs(all_lines)
    )
    single_centers, single_lines = (
        StairEscalatorElevatorDetector.detect_escalator_single(all_lines)
    )
    step_centers, step_lines = (
        StairEscalatorElevatorDetector.detect_escalator_by_step_length(all_lines)
    )
    legacy_centers, legacy_lines = (
        StairEscalatorElevatorDetector.detect_escalator_legacy(all_lines)
    )

    # center 후보 통합
    all_centers_vec2 = pair_centers + single_centers + step_centers + legacy_centers
    all_detected_lines = pair_lines + single_lines + step_lines + legacy_lines  # (현재는 사용 X)

    # center 후보가 여러 개 겹치므로, 일정 거리 이내는 하나로 합침
    esc_data = StairEscalatorElevatorDetector.cluster_escalator_centers(
        all_centers_vec2
    )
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
    # 1) 기존 X자 기반 엘리베이터
    elevator_entrances = StairEscalatorElevatorDetector.detect_elevator_entrance(
        all_lines, StairEscalatorElevatorDetector.SCALE
    )

    # 2) 새 패턴: 짧은 선 + X자 구조
    shortline_elevators = (
        StairEscalatorElevatorDetector.detect_elevator_by_short_line(
            all_lines, StairEscalatorElevatorDetector.SCALE
        )
    )
    print(f"[ELEV] X자+짧은선 기반 엘리베이터: {len(shortline_elevators)}개")

    # ---- 엘리베이터 좌표 리스트 생성 ----
    elevator_entrance_points = [(ex, ey) for ex, ey, _ in elevator_entrances]

    # ---- 추가 패턴 좌표 합치기 ----
    elevator_entrance_points.extend(shortline_elevators)

    # ---- 박스 선 리스트는 기존 엘레베이터만 사용 ----
    elevator_boxes = [box_lines for _, _, box_lines in elevator_entrances]

    # =====================================================
    # 엘레베이터 근처 에스컬레이터 제거 (오탐지 필터)
    # =====================================================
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
    print(
        f"[ESC] 엘레베이터 근처 에스컬레이터 {removed_count}개 제거, 최종: {len(esc_data)}개"
    )

    # --- 기존 CIRCLE/POINT 삭제 (ENTRANCE/ESCALATOR/ELEVATOR 레이어) ---
    for e in list(msp):
        if (
            e.dxftype() in ("POINT", "CIRCLE")
            and e.dxf.layer
            in ["ENTRANCE_MARKS", "ESCALATOR_MARKS", "ELEVATOR_MARKS"]
        ):
            msp.delete_entity(e)
        # 이전에 생성된 ESCALATOR_DETECTED, ELEVATOR_BOX 레이어의 LINE도 삭제
        if (
            e.dxftype() == "LINE"
            and e.dxf.layer in ["ESCALATOR_DETECTED", "ELEVATOR_BOX"]
        ):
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

    # --- 에스컬레이터 표시: POINT (발판 위에 점 표시, 10개마다 하나 샘플링) ---
    for cx, cy, steps in esc_data:
        step_sample = steps[::10] if len(steps) > 10 else steps
        for step in step_sample:
            mid = StairEscalatorElevatorDetector.get_midpoint(step)
            msp.add_point(
                (mid.x, mid.y, 0.0),
                dxfattribs={"layer": "ESCALATOR_MARKS", "color": 5},
            )

    # --- 계단 제일 끝선의 중심 표시: POINT ---
    # 목표 좌표: 사용자가 지정한 위치에 가까운 끝선 선택
    target_point = (147.0722, 95.1763)

    for c in clusters:
        lines = [l for g in c for l in g]
        pt = StairEscalatorElevatorDetector.get_edge_line_center(lines, target_point)
        msp.add_point(
            (pt.x, pt.y, 0.0),
            dxfattribs={"layer": "ENTRANCE_MARKS", "color": 1},
        )

    # --- 엘레베이터 입구 표시: POINT (노란색) ---
    for ex, ey in elevator_entrance_points:
        msp.add_point(
            (ex, ey, 0.0),
            dxfattribs={"layer": "ELEVATOR_MARKS", "color": 2},
        )

    # --- 엘레베이터 사각형 표시: LINE (노란색) ---
    for box_lines in elevator_boxes:
        for line in box_lines:
            msp.add_line(
                (line.dxf.start.x, line.dxf.start.y),
                (line.dxf.end.x, line.dxf.end.y),
                dxfattribs={"layer": "ELEVATOR_BOX", "color": 2},
            )

    # --- 저장 ---
    base_name = os.path.splitext(os.path.basename(input_file))[0]
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    out_path = os.path.join(output_dir, f"auto_detect_final_{base_name}_{timestamp}.dxf")

    try:
        doc.saveas(out_path)
    except PermissionError:
        print(f"[경고] 파일이 사용 중입니다. 다른 이름으로 저장합니다.")
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
        out_path = os.path.join(output_dir, f"auto_detect_final_{base_name}_{timestamp}.dxf")
        doc.saveas(out_path)
    print(f"[OK] 저장 완료: {os.path.basename(out_path)}")
    print(f"  - 계단: {len(clusters)}개")
    print(f"  - 에스컬레이터: {len(esc_data)}개")
    print(f"  - 엘리베이터: {len(elevator_entrance_points)}개\n")


if __name__ == "__main__":
    main()
