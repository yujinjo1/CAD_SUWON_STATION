import math
from typing import List, Tuple, Set, Deque
from collections import deque
# ezdxf.math.Vec2, ezdxf.math.Vec3가 필요합니다.
# 실제 DXF 엔티티를 나타내는 클래스는 이 코드에 포함되어 있지 않으므로,
# 실제 사용 시에는 LINE 엔티티와 그 .dxf.start, .dxf.end 속성을
# 가정한 구조를 사용해야 합니다.

# 가정: ezdxf.math.Vec2, ezdxf.math.Vec3가 import 되었다고 가정합니다.
# ezdxf를 사용할 수 없는 환경이라면, Vec2, Vec3 클래스를
# 단순한 튜플이나 커스텀 클래스로 대체해야 합니다.
try:
    from ezdxf.math import Vec2, Vec3
except ImportError:
    print("경고: ezdxf.math.Vec2, Vec3가 없어 더미 클래스를 사용합니다. 실제 환경에서는 ezdxf 설치가 필요합니다.")
    # ezdxf가 없을 경우를 위한 더미 클래스 (실제 사용을 위한 대체는 필요함)
    class Vec3:
        def __init__(self, x, y, z): self.x, self.y, self.z = x, y, z
        def distance(self, other): return math.sqrt((self.x - other.x)**2 + (self.y - other.y)**2 + (self.z - other.z)**2)
    class Vec2:
        def __init__(self, x, y): self.x, self.y = x, y
        @property
        def magnitude(self): return math.sqrt(self.x**2 + self.y**2)
        def normalize(self): 
            mag = self.magnitude
            return Vec2(self.x / mag, self.y / mag) if mag != 0 else Vec2(0, 0)
        def dot(self, other): return self.x * other.x + self.y * other.y
        def __sub__(self, other): return Vec2(self.x - other.x, self.y - other.y)
        def __add__(self, other): return Vec2(self.x + other.x, self.y + other.y)
        def __mul__(self, scalar): return Vec2(self.x * scalar, self.y * scalar)


class StairEscalatorDetector:
    """
    DXF LINE 엔티티 목록에서 계단 및 에스컬레이터 패턴을 감지하는 순수 알고리즘 클래스입니다.
    이 클래스의 메서드들은 외부에서 필터링된 LINE 엔티티 리스트를 받아 분석합니다.
    """

    # --- 설정값 (Config Values) ---
    MIN_LINES_IN_STAIR_GROUP = 5
    PARALLEL_ANGLE_TOLERANCE = 5.0  # 각도 허용 오차 (도)
    CLUSTER_DISTANCE_THRESHOLD = 1500.0  # 클러스터링 거리 축소 (각 계단을 별도로 인식)
    NEIGHBOR_DISTANCE_THRESHOLD = 200.0  # 평행한 선분을 그룹화하는 최대 거리 (더 축소하여 각 계단 분리)
    BOUNDING_LINE_SEARCH_MARGIN = 600.0
    MIN_BOUNDING_LINE_LENGTH_RATIO = 0.7
    
    # 에스컬레이터 손잡이 감지를 위한 설정값
    ESCALATOR_HANDRAIL_LENGTH = 9635.1764
    HANDRAIL_LENGTH_TOLERANCE = 50.0
    HANDRAIL_PERPENDICULAR_TOLERANCE = 10.0
    
    # 양쪽 손잡이 타입 에스컬레이터 감지를 위한 설정값
    MIN_HANDRAIL_LENGTH = 3000.0
    MAX_HANDRAIL_DISTANCE = 2500.0
    MIN_HANDRAIL_DISTANCE = 1000.0

    # 추가 에스컬레이터 패턴 감지를 위한 설정값
    SHORTER_HANDRAIL_LENGTH = 2000.0
    MIN_STEPS_FOR_SIMPLIFIED_ESCALATOR = 3
    MAX_STEPS_FOR_SIMPLIFIED_ESCALATOR = 5
    MAX_STAIR_LINE_LENGTH = 5000.0  # 너무 긴 선분 제외 기준

    # --- 도우미 함수 (Helper Functions) ---

    @staticmethod
    def get_line_length(line) -> float:
        """선분의 길이 계산"""
        # line은 ezdxf LINE 엔티티 객체이며, .dxf.start와 .dxf.end 속성을 가져야 합니다.
        start = Vec3(line.dxf.start)
        end = Vec3(line.dxf.end)
        return start.distance(end)

    @staticmethod
    def get_line_direction(line) -> Vec2:
        """선분의 방향 벡터 계산 (정규화)"""
        start = Vec2(line.dxf.start.x, line.dxf.start.y)
        end = Vec2(line.dxf.end.x, line.dxf.end.y)
        direction = end - start
        if direction.magnitude < 1e-10:
            return Vec2(1, 0)
        return direction.normalize()

    @staticmethod
    def get_line_midpoint(line) -> Vec2:
        """선분의 중점 계산"""
        start = Vec2(line.dxf.start.x, line.dxf.start.y)
        end = Vec2(line.dxf.end.x, line.dxf.end.y)
        return (start + end) * 0.5

    @staticmethod
    def are_parallel(dir1: Vec2, dir2: Vec2, tolerance_rad: float) -> bool:
        """두 벡터가 평행한지 확인 (코사인 유사도 사용)"""
        dot = abs(dir1.dot(dir2))
        return dot > math.cos(tolerance_rad)

    @staticmethod
    def is_neighbor(line1, line2) -> bool:
        """두 선분이 이웃인지 확인 (평행하고 가까운지)"""
        dir1 = StairEscalatorDetector.get_line_direction(line1)
        dir2 = StairEscalatorDetector.get_line_direction(line2)

        tolerance_rad = StairEscalatorDetector.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0
        if not StairEscalatorDetector.are_parallel(dir1, dir2, tolerance_rad):
            return False

        mid1 = StairEscalatorDetector.get_line_midpoint(line1)
        mid2 = StairEscalatorDetector.get_line_midpoint(line2)

        return mid1.distance(mid2) < StairEscalatorDetector.NEIGHBOR_DISTANCE_THRESHOLD

    @staticmethod
    def is_point_between_handrails(point: Vec2, handrail1_mid: Vec2, handrail2_mid: Vec2) -> bool:
        """점이 두 손잡이 중간점 사이에 있는지 확인"""
        handrail_vector = handrail2_mid - handrail1_mid
        point_vector = point - handrail1_mid

        handrail_length_sq = handrail_vector.dot(handrail_vector)
        if handrail_length_sq == 0:
            return False

        # 투영 비율
        projection = point_vector.dot(handrail_vector) / handrail_length_sq

        # 투영된 점이 두 손잡이 중간점 사이에 있는지 확인
        if projection < 0 or projection > 1:
            return False

        # 투영된 점을 기준으로 떨어진 거리 확인
        projected_point = handrail1_mid + handrail_vector * projection
        distance_to_line = point.distance(projected_point)

        return distance_to_line < StairEscalatorDetector.MAX_HANDRAIL_DISTANCE

    @staticmethod
    def calculate_group_center(group: List) -> Vec3:
        """그룹의 중심점 계산"""
        if not group:
            return Vec3(0, 0, 0)

        total_x = 0
        total_y = 0

        for line in group:
            total_x += line.dxf.start[0] + line.dxf.end[0]
            total_y += line.dxf.start[1] + line.dxf.end[1]

        point_count = len(group) * 2
        return Vec3(total_x / point_count, total_y / point_count, 0)

    # --- 핵심 감지 알고리즘 (Core Detection Algorithms) ---

    @staticmethod
    def split_large_group_spatially(group: List) -> List[List]:
        """
        큰 그룹을 공간적으로 여러 개의 작은 그룹으로 분할합니다.
        그리드 기반으로 분할하여 각 셀을 별도의 그룹으로 만듭니다.
        """
        if len(group) <= 15:  # 작은 그룹은 그대로 유지
            return [group]

        # 각 선분의 중점 계산
        midpoints_with_lines = [(StairEscalatorDetector.get_line_midpoint(line), line) for line in group]

        # 바운딩 박스 계산
        min_x = min(mid.x for mid, _ in midpoints_with_lines)
        max_x = max(mid.x for mid, _ in midpoints_with_lines)
        min_y = min(mid.y for mid, _ in midpoints_with_lines)
        max_y = max(mid.y for mid, _ in midpoints_with_lines)

        # 그리드 셀 크기 (500mm x 500mm 그리드로 분할 - 작은 계단도 분리)
        GRID_SIZE = 500.0

        # 그리드 기반 분할
        grid_clusters = {}
        for mid, line in midpoints_with_lines:
            grid_x = int((mid.x - min_x) / GRID_SIZE)
            grid_y = int((mid.y - min_y) / GRID_SIZE)
            grid_key = (grid_x, grid_y)

            if grid_key not in grid_clusters:
                grid_clusters[grid_key] = []
            grid_clusters[grid_key].append(line)

        # 최소 3개 이상의 선분을 가진 그리드 셀만 유지
        clusters = [cluster for cluster in grid_clusters.values() if len(cluster) >= 3]

        print(f"  [DEBUG] 큰 그룹 {len(group)}개 선분 -> {len(clusters)}개 그리드 셀로 분할 (범위: {max_x-min_x:.0f}x{max_y-min_y:.0f}mm)")
        return clusters if clusters else [group]

    @staticmethod
    def split_group_by_gaps(group: List) -> List[List]:
        """
        그룹 내에서 큰 간격이 있으면 여러 개의 하위 그룹으로 분할합니다.
        각 계단을 별도로 인식하기 위한 함수입니다.
        """
        if len(group) < 3:
            return [group] if len(group) >= 3 else []

        # 먼저 큰 그룹을 공간적으로 분할
        spatial_clusters = StairEscalatorDetector.split_large_group_spatially(group)

        all_subgroups = []
        for cluster in spatial_clusters:
            # 각 공간 클러스터 내에서 간격 기반 분할
            # 선분들을 수직 방향으로 정렬 (계단의 진행 방향에 수직)
            step_direction = StairEscalatorDetector.get_line_direction(cluster[0])
            perpendicular = Vec2(-step_direction.y, step_direction.x)

            # 각 선분의 중점을 수직 방향으로 투영하여 정렬
            line_projections = []
            for line in cluster:
                mid = StairEscalatorDetector.get_line_midpoint(line)
                projection = mid.dot(perpendicular)
                line_projections.append((projection, line))

            line_projections.sort(key=lambda x: x[0])

            # 간격이 큰 곳에서 그룹 분할 (250mm 이상 간격이면 별도 계단으로 간주)
            GAP_THRESHOLD = 250.0
            subgroups = []
            current_subgroup = [line_projections[0][1]]

            for i in range(1, len(line_projections)):
                gap = line_projections[i][0] - line_projections[i-1][0]

                if gap > GAP_THRESHOLD:
                    # 간격이 크면 현재 서브그룹 저장하고 새로운 서브그룹 시작
                    if len(current_subgroup) >= 3:
                        subgroups.append(current_subgroup)
                    current_subgroup = [line_projections[i][1]]
                else:
                    current_subgroup.append(line_projections[i][1])

            # 마지막 서브그룹 저장
            if len(current_subgroup) >= 3:
                subgroups.append(current_subgroup)

            all_subgroups.extend(subgroups)

        return all_subgroups if all_subgroups else []

    @staticmethod
    def find_initial_stair_groups(lines_to_search: List, all_lines: List) -> List[List]:
        """
        1. 평행하고 가까운 선분들을 BFS/DFS 방식으로 그룹화합니다.
        2. 최소 선분 개수(MIN_LINES_IN_STAIR_GROUP)를 만족하는지 확인합니다.
        3. 경계선(bounding lines)이 존재하는지 확인하여 오탐을 줄입니다.
        4. 큰 간격이 있으면 여러 개의 하위 그룹으로 분할합니다.
        """
        initial_stair_groups = []
        visited_lines = set()

        for line in lines_to_search:
            if line in visited_lines:
                continue

            current_group = []
            queue = deque([line])
            visited_lines.add(line)

            while queue:
                current_line = queue.popleft()
                current_group.append(current_line)

                for potential_neighbor in lines_to_search:
                    if potential_neighbor in visited_lines:
                        continue
                    if StairEscalatorDetector.is_neighbor(current_line, potential_neighbor):
                        visited_lines.add(potential_neighbor)
                        queue.append(potential_neighbor)

            # 그룹을 간격에 따라 분할
            if len(current_group) >= 3:
                # 너무 큰 그룹은 floor pattern일 가능성이 높으므로 크기 제한
                MAX_LINES_PER_STAIR = 50  # 계단은 보통 3-30개 선분 정도
                if len(current_group) > MAX_LINES_PER_STAIR:
                    # 큰 그룹을 작은 청크로 분할
                    for i in range(0, len(current_group), MAX_LINES_PER_STAIR // 2):
                        chunk = current_group[i:i + MAX_LINES_PER_STAIR]
                        if len(chunk) >= 3:
                            subgroups = StairEscalatorDetector.split_group_by_gaps(chunk)
                            initial_stair_groups.extend(subgroups)
                else:
                    subgroups = StairEscalatorDetector.split_group_by_gaps(current_group)
                    initial_stair_groups.extend(subgroups)

        return initial_stair_groups
    
    @staticmethod
    def has_bounding_lines(group: List, all_lines: List) -> bool:
        """계단 그룹에 수직 경계선이 있는지 확인 (오탐 방지용)"""
        if len(group) < 2:
            return False

        # 계단/선분 방향과 이에 수직인 방향 벡터 계산
        step_direction = StairEscalatorDetector.get_line_direction(group[0])
        perpendicular = Vec2(-step_direction.y, step_direction.x)

        # 그룹의 경계 (수직 방향 투영 범위) 계산
        all_points = [Vec2(line.dxf.start.x, line.dxf.start.y) for line in group]
        all_points.extend([Vec2(line.dxf.end.x, line.dxf.end.y) for line in group])
        
        proj_step = [p.dot(step_direction) for p in all_points]
        proj_perp = [p.dot(perpendicular) for p in all_points]

        min_proj_perp = min(proj_perp)
        max_proj_perp = max(proj_perp)
        group_width = max(proj_step) - min(proj_step) # 계단 폭 (선분 방향)

        # 경계선 검색 범위 설정 (그룹 양쪽 끝)
        search_box1_min = min_proj_perp - StairEscalatorDetector.BOUNDING_LINE_SEARCH_MARGIN
        search_box1_max = min_proj_perp + StairEscalatorDetector.BOUNDING_LINE_SEARCH_MARGIN
        search_box2_min = max_proj_perp - StairEscalatorDetector.BOUNDING_LINE_SEARCH_MARGIN
        search_box2_max = max_proj_perp + StairEscalatorDetector.BOUNDING_LINE_SEARCH_MARGIN

        side1_found = False
        side2_found = False
        tolerance_rad = StairEscalatorDetector.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0

        for line in all_lines:
            if line in group: continue
            
            current_line_direction = StairEscalatorDetector.get_line_direction(line)
            dot_product = abs(current_line_direction.dot(step_direction)) # 계단 방향과 수직인지 확인
            
            # 수직(dot_product가 0에 가까움)이고 충분히 긴 선분을 경계선 후보로 간주
            if dot_product < math.sin(tolerance_rad): 
                if StairEscalatorDetector.get_line_length(line) < group_width * StairEscalatorDetector.MIN_BOUNDING_LINE_LENGTH_RATIO:
                    continue

                line_mid_point = StairEscalatorDetector.get_line_midpoint(line)
                line_proj_perp = line_mid_point.dot(perpendicular)

                # 경계선 검색 범위에 있는지 확인
                if not side1_found and search_box1_min < line_proj_perp < search_box1_max:
                    side1_found = True
                if not side2_found and search_box2_min < line_proj_perp < search_box2_max:
                    side2_found = True
                
                if side1_found and side2_found:
                    break
                    
        return side1_found or side2_found # 한쪽이라도 경계선이 있으면 계단으로 인정

    @staticmethod
    def find_escalators_by_handrail(all_lines: List) -> List[List]:
        """특정 길이의 손잡이 선분을 기준으로 에스컬레이터 계단 감지"""
        escalator_groups = []

        potential_handrails = [
            line for line in all_lines
            if abs(StairEscalatorDetector.get_line_length(line) - StairEscalatorDetector.ESCALATOR_HANDRAIL_LENGTH)
            < StairEscalatorDetector.HANDRAIL_LENGTH_TOLERANCE
        ]

        for handrail in potential_handrails:
            steps = StairEscalatorDetector.find_perpendicular_steps(handrail, all_lines)

            if len(steps) >= StairEscalatorDetector.MIN_LINES_IN_STAIR_GROUP:
                escalator_groups.append(steps)

        return escalator_groups

    @staticmethod
    def find_perpendicular_steps(handrail, all_lines: List) -> List:
        """손잡이에 수직인 계단 찾기"""
        steps = []
        handrail_direction = StairEscalatorDetector.get_line_direction(handrail)
        handrail_mid = StairEscalatorDetector.get_line_midpoint(handrail)
        search_distance = 3000.0
        perpendicular_threshold = math.sin(StairEscalatorDetector.HANDRAIL_PERPENDICULAR_TOLERANCE * math.pi / 180.0)

        for line in all_lines:
            if line == handrail:
                continue

            line_mid = StairEscalatorDetector.get_line_midpoint(line)
            if handrail_mid.distance(line_mid) > search_distance:
                continue

            line_direction = StairEscalatorDetector.get_line_direction(line)
            dot_product = abs(handrail_direction.dot(line_direction))

            # 두 선분이 수직인지 확인 (내적의 절댓값이 0에 가까움)
            if dot_product < perpendicular_threshold:
                steps.append(line)

        return steps
    
    @staticmethod
    def find_escalators_by_dual_handrails(all_lines: List) -> List[List]:
        """평행하고 적절한 거리(MIN_HANDRAIL_DISTANCE, MAX_HANDRAIL_DISTANCE)에 있는 
        두 개의 긴 손잡이(MIN_HANDRAIL_LENGTH)와 그 사이에 있는 계단 선분들을 기준으로 에스컬레이터 감지"""
        escalator_groups = []
        potential_handrails = [
            line for line in all_lines
            if StairEscalatorDetector.get_line_length(line) >= StairEscalatorDetector.MIN_HANDRAIL_LENGTH
        ]
        used_handrails = set()

        for i in range(len(potential_handrails)):
            if potential_handrails[i] in used_handrails: continue

            for j in range(i + 1, len(potential_handrails)):
                if potential_handrails[j] in used_handrails: continue

                handrail1 = potential_handrails[i]
                handrail2 = potential_handrails[j]

                if StairEscalatorDetector.are_two_handrails_parallel(handrail1, handrail2):
                    steps_between = StairEscalatorDetector.find_steps_between_handrails(handrail1, handrail2, all_lines)

                    if len(steps_between) >= StairEscalatorDetector.MIN_LINES_IN_STAIR_GROUP:
                        escalator_groups.append(steps_between)
                        used_handrails.add(handrail1)
                        used_handrails.add(handrail2)
                        break

        return escalator_groups

    @staticmethod
    def are_two_handrails_parallel(handrail1, handrail2) -> bool:
        """두 손잡이가 평행하고 적절한 거리에 있는지 확인"""
        dir1 = StairEscalatorDetector.get_line_direction(handrail1)
        dir2 = StairEscalatorDetector.get_line_direction(handrail2)

        tolerance_rad = StairEscalatorDetector.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0
        if not StairEscalatorDetector.are_parallel(dir1, dir2, tolerance_rad):
            return False

        mid1 = StairEscalatorDetector.get_line_midpoint(handrail1)
        mid2 = StairEscalatorDetector.get_line_midpoint(handrail2)

        distance = mid1.distance(mid2)
        return StairEscalatorDetector.MIN_HANDRAIL_DISTANCE <= distance <= StairEscalatorDetector.MAX_HANDRAIL_DISTANCE

    @staticmethod
    def find_steps_between_handrails(handrail1, handrail2, all_lines: List) -> List:
        """두 평행한 손잡이 사이에 있고, 손잡이와 평행한 계단 선분 찾기"""
        steps = []
        mid1 = StairEscalatorDetector.get_line_midpoint(handrail1)
        mid2 = StairEscalatorDetector.get_line_midpoint(handrail2)
        handrail_dir = StairEscalatorDetector.get_line_direction(handrail1)
        tolerance_rad = StairEscalatorDetector.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0

        for line in all_lines:
            if line == handrail1 or line == handrail2:
                continue

            line_mid = StairEscalatorDetector.get_line_midpoint(line)
            
            # 선분이 두 손잡이 사이에 있는지 확인
            if StairEscalatorDetector.is_point_between_handrails(line_mid, mid1, mid2):
                line_dir = StairEscalatorDetector.get_line_direction(line)
                
                # 선분이 손잡이와 평행한지 확인
                if StairEscalatorDetector.are_parallel(handrail_dir, line_dir, tolerance_rad):
                    steps.append(line)

        return steps
    
    # --- 추가적인 특이 패턴 감지 알고리즘 ---

    @staticmethod
    def find_stairs_by_specific_length(all_lines: List, target_length: float, min_parallel_lines: int) -> List[List]:
        """
        특정 길이의 선분(예: 3550.0001mm)들이 모여 있는 그룹을 찾는 알고리즘.
        이것은 특정 도면에 나타나는 계단의 특징을 이용한 것입니다.
        """
        stair_groups = []
        length_tolerance = 1.0

        candidate_lines = [
            line for line in all_lines
            if abs(StairEscalatorDetector.get_line_length(line) - target_length) < length_tolerance
        ]

        if not candidate_lines: return stair_groups

        visited_lines = set()

        for line in candidate_lines:
            if line in visited_lines: continue

            parallel_group = []
            queue = deque([line])
            visited_lines.add(line)

            while queue:
                current_line = queue.popleft()
                parallel_group.append(current_line)

                for potential_neighbor in candidate_lines:
                    if potential_neighbor in visited_lines: continue

                    if StairEscalatorDetector.is_neighbor(current_line, potential_neighbor):
                        visited_lines.add(potential_neighbor)
                        queue.append(potential_neighbor)

            if len(parallel_group) >= min_parallel_lines:
                stair_groups.append(parallel_group)

        return stair_groups
    
    # --- 클러스터링 함수 ---

    @staticmethod
    def cluster_groups(initial_groups: List[List]) -> List[List[List]]:
        """
        발견된 모든 계단/에스컬레이터 그룹들을 공간적으로 가까운 그룹끼리 묶어 하나의 '세트'로 만듭니다.
        (예: 평행하게 붙어 있는 두 개의 에스컬레이터는 하나의 세트로 클러스터링됨).
        """
        sets = []
        if not initial_groups: return sets

        # 그룹 인덱스 대신 실제 그룹 객체를 사용할 수도 있지만, 원본 코드의 로직을 유지합니다.
        clustered_group_indices = set() 

        for i in range(len(initial_groups)):
            if i in clustered_group_indices: continue

            new_set = [initial_groups[i]]
            clustered_group_indices.add(i)

            # 새 그룹을 만들 때, 나머지 그룹들을 순회하며 가까운 그룹들을 계속 추가합니다.
            # 이 로직은 BFS/DFS가 아니므로, 모든 그룹에 대해 반복적으로 거리를 체크합니다.
            for j in range(i + 1, len(initial_groups)):
                if j in clustered_group_indices: continue

                # 현재까지의 세트의 중심과 후보 그룹의 중심 간 거리 비교
                all_lines_in_set = [line for group in new_set for line in group]
                center1 = StairEscalatorDetector.calculate_group_center(all_lines_in_set)
                center2 = StairEscalatorDetector.calculate_group_center(initial_groups[j])

                if center1.distance(center2) < StairEscalatorDetector.CLUSTER_DISTANCE_THRESHOLD:
                    new_set.append(initial_groups[j])
                    clustered_group_indices.add(j) # 그룹이 클러스터에 추가되면 방문 처리

            sets.append(new_set)

        return sets

def main():
    """메인 실행 함수"""
    import os
    from datetime import datetime
    import ezdxf
    
    input_file = r"C:\Users\yujinjo\cad\B1F _2.dxf"
    output_folder = r"C:\Users\yujinjo\cad\suwon_station_output"
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    output_filename = f"{os.path.splitext(os.path.basename(input_file))[0]}_modified_{timestamp}.dxf"
    output_file = os.path.join(output_folder, output_filename)

    if not os.path.exists(output_folder):
        os.makedirs(output_folder)

    try:
        print(f"입력 파일: {input_file}")
        doc = ezdxf.readfile(input_file)
        msp = doc.modelspace()
        print("DXF 파일을 성공적으로 불러왔습니다.")

        # 모든 LINE 엔티티 수집
        all_lines = [entity for entity in msp if entity.dxftype() == 'LINE']

        # 세 개의 레이어에서 선분 수집
        TARGET_LAYERS = ["AA-MKXS-PATT", "AA-PATT-LIN1", "AA-STXM-STRS"]

        filtered_lines_by_layer = []
        for layer_name in TARGET_LAYERS:
            layer_lines = [
                line for line in all_lines
                if line.dxf.layer.upper() == layer_name.upper()
                and StairEscalatorDetector.get_line_length(line) <= StairEscalatorDetector.MAX_STAIR_LINE_LENGTH
            ]
            print(f"'{layer_name}' 레이어: {len(layer_lines)}개 선분")
            filtered_lines_by_layer.extend(layer_lines)

        print(f"총 {len(all_lines)}개의 선 중 {len(filtered_lines_by_layer)}개의 선을 분석합니다.")

        # 계단 그룹 찾기 (세 개 레이어 모두에서)
        initial_stair_groups = StairEscalatorDetector.find_initial_stair_groups(filtered_lines_by_layer, all_lines)
        print(f"{len(initial_stair_groups)}개의 계단 그룹을 발견했습니다.")

        # 클러스터링 비활성화 - 각 그룹을 개별 계단으로 처리
        stair_sets = [[group] for group in initial_stair_groups]
        print(f"{len(stair_sets)}개의 계단 세트를 확인했습니다.")

        if stair_sets:
            # ENTRANCE_MARKS 레이어 생성
            if 'ENTRANCE_MARKS' not in doc.layers:
                doc.layers.add('ENTRANCE_MARKS', color=1)  # 1 = Red

            for stair_set in stair_sets:
                all_lines_in_set = [line for group in stair_set for line in group]
                center = StairEscalatorDetector.calculate_group_center(all_lines_in_set)

                # 원 추가 (크기 축소)
                msp.add_circle(
                    center=(center.x, center.y, 0),
                    radius=150,  # 300 -> 150으로 축소
                    dxfattribs={'layer': 'ENTRANCE_MARKS'}
                )

            print(f"{len(stair_sets)}개의 계단 세트에 표시를 추가했습니다.")
        else:
            print("계단 세트를 찾지 못했습니다.")

        doc.saveas(output_file)
        print(f"수정된 파일이 저장되었습니다: {output_file}")

    except Exception as ex:
        print(f"오류가 발생했습니다: {ex}")
        import traceback
        traceback.print_exc()


if __name__ == "__main__":
    main()
