import math
import os
from datetime import datetime
from collections import deque
from typing import List, Tuple, Set
import traceback
import ezdxf
from ezdxf.math import Vec2, Vec3


class DxfModifier:
    """DXF 파일에서 계단과 에스컬레이터를 감지하고 표시하는 클래스"""

    # 알고리즘을 위한 설정값
    MIN_LINES_IN_STAIR_GROUP = 5
    PARALLEL_ANGLE_TOLERANCE = 5.0
    CLUSTER_DISTANCE_THRESHOLD = 3000.0

    # ===== 오탐지 방지 로직 =====
    # 기존 1000mm에서 5000mm로 증가
    # 이유: 동그라미나 다른 객체로 인해 계단 선분이 잘린 경우에도
    #       앞쪽의 평행한 선분들까지 모두 하나의 계단으로 인식하기 위함
    # 효과: AA-STXM-STRS 레이어의 평행한 선분들을 더 넓은 범위에서 그룹화
    NEIGHBOR_DISTANCE_THRESHOLD = 5000.0
    # =========================

    BOUNDING_LINE_SEARCH_MARGIN = 600.0
    MIN_BOUNDING_LINE_LENGTH_RATIO = 0.7
    STAIR_LAYER_NAME = "AA-STXM-STRS"
    PATTERN_LAYER_NAME = "AA-PATT-LIN1"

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

    # 에스컬레이터 손잡이 등 너무 긴 선분 제외
    MAX_STAIR_LINE_LENGTH = 5000.0

    @staticmethod
    def main():
        """메인 실행 함수"""
        input_file = r"C:\Users\yujinjo\cad\B1F.dxf"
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

            # 레이어 필터링 및 긴 선분 제외
            filtered_lines_by_layer = [
                line for line in all_lines
                if line.dxf.layer.upper() == DxfModifier.STAIR_LAYER_NAME.upper()
                and DxfModifier.get_line_length(line) <= DxfModifier.MAX_STAIR_LINE_LENGTH
            ]

            print(f"총 {len(all_lines)}개의 선 중 '{DxfModifier.STAIR_LAYER_NAME}' 레이어에 속한 "
                  f"{len(filtered_lines_by_layer)}개의 선을 분석합니다 (긴 손잡이 제외).")

            # 초기 계단 그룹 찾기
            visited_lines = set()
            initial_stair_groups = []

            for line in filtered_lines_by_layer:
                if line in visited_lines:
                    continue

                current_group = []
                queue = deque([line])
                visited_lines.add(line)

                while queue:
                    current_line = queue.popleft()
                    current_group.append(current_line)

                    for potential_neighbor in filtered_lines_by_layer:
                        if potential_neighbor in visited_lines:
                            continue
                        if DxfModifier.is_neighbor(current_line, potential_neighbor):
                            visited_lines.add(potential_neighbor)
                            queue.append(potential_neighbor)

                if (len(current_group) >= DxfModifier.MIN_LINES_IN_STAIR_GROUP and
                    DxfModifier.has_bounding_lines(current_group, all_lines)):
                    initial_stair_groups.append(current_group)

            print(f"{len(initial_stair_groups)}개의 최종 계단 그룹을 발견했습니다.")

            # 에스컬레이터 손잡이 기반 감지
            escalator_groups = DxfModifier.find_escalators_by_handrail(filtered_lines_by_layer)
            print(f"손잡이 기반으로 {len(escalator_groups)}개의 에스컬레이터를 추가로 발견했습니다.")

            # AA-PATT-LIN1 레이어에서 계단 패턴 감지
            pattern_lines = [
                line for line in all_lines
                if line.dxf.layer.upper() == DxfModifier.PATTERN_LAYER_NAME.upper()
            ]
            print(f"'{DxfModifier.PATTERN_LAYER_NAME}' 레이어에 {len(pattern_lines)}개의 선분이 있습니다.")

            pattern_stair_groups = DxfModifier.find_stairs_by_pattern(pattern_lines)
            print(f"패턴 기반으로 {len(pattern_stair_groups)}개의 계단 그룹을 발견했습니다.")

            # 양쪽 손잡이 타입 에스컬레이터 감지
            dual_handrail_escalators = DxfModifier.find_escalators_by_dual_handrails(filtered_lines_by_layer)
            print(f"양쪽 손잡이 기반으로 {len(dual_handrail_escalators)}개의 에스컬레이터를 추가로 발견했습니다.")

            # 더 짧은 손잡이 타입 에스컬레이터 감지
            shorter_handrail_escalators = DxfModifier.find_escalators_by_shorter_handrails(filtered_lines_by_layer)
            print(f"더 짧은 손잡이 기반으로 {len(shorter_handrail_escalators)}개의 에스컬레이터를 추가로 발견했습니다.")

            # 간소화된 에스컬레이터 감지
            simplified_escalators = DxfModifier.find_simplified_escalators(filtered_lines_by_layer)
            print(f"간소화된 패턴으로 {len(simplified_escalators)}개의 에스컬레이터를 추가로 발견했습니다.")

            # 특정 길이 기반 계단 감지
            specific_length_stairs = DxfModifier.find_stairs_by_specific_length(filtered_lines_by_layer)
            print(f"3550.0001mm 선분 기반으로 {len(specific_length_stairs)}개의 계단을 추가로 발견했습니다.")

            # 특정 길이 기반 에스컬레이터 쌍 감지
            specific_length_escalators = DxfModifier.find_escalators_by_specific_length(filtered_lines_by_layer)
            print(f"1005.0000mm 선분 기반으로 {len(specific_length_escalators)}개의 에스컬레이터를 추가로 발견했습니다.")

            # 모든 계단 그룹 합치기
            all_stair_groups = (initial_stair_groups + escalator_groups + pattern_stair_groups +
                               dual_handrail_escalators + shorter_handrail_escalators +
                               simplified_escalators + specific_length_stairs + specific_length_escalators)

            stair_sets = DxfModifier.cluster_groups(all_stair_groups)
            print(f"전체 클러스터링 후, {len(stair_sets)}개의 최종 계단/에스컬레이터 세트를 확인했습니다.")

            if stair_sets:
                # ENTRANCE_MARKS 레이어 생성
                if 'ENTRANCE_MARKS' not in doc.layers:
                    doc.layers.add('ENTRANCE_MARKS', color=1)  # 1 = Red

                for stair_set in stair_sets:
                    all_lines_in_set = [line for group in stair_set for line in group]
                    entrance_point = DxfModifier.calculate_entrance_point(all_lines_in_set)

                    # 원 추가
                    circle = msp.add_circle(
                        center=(entrance_point.x, entrance_point.y, entrance_point.z),
                        radius=300,
                        dxfattribs={'layer': 'ENTRANCE_MARKS'}
                    )

                print(f"{len(stair_sets)}개의 계단/에스컬레이터 세트에 최종 표시를 추가했습니다.")
            else:
                print("지정된 레이어에서 모든 조건을 만족하는 계단 세트를 찾지 못했습니다.")

            doc.saveas(output_file)
            print(f"수정된 파일이 다음 경로에 저장되었습니다: {output_file}")

        except Exception as ex:
            print(f"오류가 발생했습니다: {ex}")
            traceback.print_exc()

    @staticmethod
    def get_line_length(line) -> float:
        """선분의 길이 계산"""
        start = Vec3(line.dxf.start)
        end = Vec3(line.dxf.end)
        return start.distance(end)

    @staticmethod
    def get_line_direction(line) -> Vec2:
        """선분의 방향 벡터 계산 (정규화)"""
        start = Vec2(line.dxf.start.x, line.dxf.start.y)
        end = Vec2(line.dxf.end.x, line.dxf.end.y)
        direction = end - start

        # 길이가 0인 선분은 기본 방향 벡터 반환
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
        """두 벡터가 평행한지 확인"""
        dot = abs(dir1.dot(dir2))
        return dot > math.cos(tolerance_rad)

    @staticmethod
    def is_neighbor(line1, line2) -> bool:
        """두 선분이 이웃인지 확인 (평행하고 가까운지)"""
        dir1 = DxfModifier.get_line_direction(line1)
        dir2 = DxfModifier.get_line_direction(line2)

        tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0
        if not DxfModifier.are_parallel(dir1, dir2, tolerance_rad):
            return False

        mid1 = DxfModifier.get_line_midpoint(line1)
        mid2 = DxfModifier.get_line_midpoint(line2)

        return mid1.distance(mid2) < DxfModifier.NEIGHBOR_DISTANCE_THRESHOLD

    @staticmethod
    def has_bounding_lines(group: List, all_lines: List) -> bool:
        """계단 그룹에 경계선이 있는지 확인"""
        if len(group) < 2:
            return False

        step_direction = DxfModifier.get_line_direction(group[0])
        perpendicular = Vec2(-step_direction.y, step_direction.x)

        # 모든 점 수집
        all_points = []
        for line in group:
            all_points.append(Vec2(line.dxf.start.x, line.dxf.start.y))
            all_points.append(Vec2(line.dxf.end.x, line.dxf.end.y))

        # 투영 계산
        proj_step = [p.dot(step_direction) for p in all_points]
        proj_perp = [p.dot(perpendicular) for p in all_points]

        min_proj_step = min(proj_step)
        max_proj_step = max(proj_step)
        min_proj_perp = min(proj_perp)
        max_proj_perp = max(proj_perp)

        group_width = max_proj_step - min_proj_step

        search_box1_min = min_proj_perp - DxfModifier.BOUNDING_LINE_SEARCH_MARGIN
        search_box1_max = min_proj_perp + DxfModifier.BOUNDING_LINE_SEARCH_MARGIN
        search_box2_min = max_proj_perp - DxfModifier.BOUNDING_LINE_SEARCH_MARGIN
        search_box2_max = max_proj_perp + DxfModifier.BOUNDING_LINE_SEARCH_MARGIN

        side1_found = False
        side2_found = False

        for line in all_lines:
            if line in group:
                continue

            current_line_direction = DxfModifier.get_line_direction(line)
            dot_product = abs(current_line_direction.dot(step_direction))

            tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0
            if dot_product < math.sin(tolerance_rad):  # 수직 확인
                if DxfModifier.get_line_length(line) < group_width * DxfModifier.MIN_BOUNDING_LINE_LENGTH_RATIO:
                    continue

                line_mid_point = DxfModifier.get_line_midpoint(line)
                line_proj_perp = line_mid_point.dot(perpendicular)

                if not side1_found and search_box1_min < line_proj_perp < search_box1_max:
                    side1_found = True
                if not side2_found and search_box2_min < line_proj_perp < search_box2_max:
                    side2_found = True
                if side1_found and side2_found:
                    break

        print(f"경계선 검사: {len(group)}개 라인, 측면1: {side1_found}, 측면2: {side2_found}")
        return side1_found or side2_found

    @staticmethod
    def calculate_entrance_point(group: List) -> Vec3:
        """계단 그룹의 입구 지점 계산"""
        if not group:
            return Vec3(0, 0, 0)

        group_dir = DxfModifier.get_line_direction(group[0])
        perpendicular = Vec2(-group_dir.y, group_dir.x)

        all_points = []
        for line in group:
            all_points.append(Vec2(line.dxf.start.x, line.dxf.start.y))
            all_points.append(Vec2(line.dxf.end.x, line.dxf.end.y))

        proj_parallel = [p.dot(group_dir) for p in all_points]
        proj_perp = [p.dot(perpendicular) for p in all_points]

        min_proj_parallel = min(proj_parallel)
        max_proj_parallel = max(proj_parallel)
        min_proj_perp = min(proj_perp)

        center_proj_parallel = (min_proj_parallel + max_proj_parallel) / 2.0
        entrance_proj_perp = min_proj_perp - 300.0

        entrance_point = group_dir * center_proj_parallel + perpendicular * entrance_proj_perp

        return Vec3(entrance_point.x, entrance_point.y, 0)

    @staticmethod
    def cluster_groups(initial_groups: List[List]) -> List[List[List]]:
        """계단 그룹들을 클러스터링"""
        sets = []
        if not initial_groups:
            return sets

        clustered_group_indices = set()

        for i in range(len(initial_groups)):
            if i in clustered_group_indices:
                continue

            new_set = [initial_groups[i]]
            clustered_group_indices.add(i)

            for j in range(i + 1, len(initial_groups)):
                if j in clustered_group_indices:
                    continue

                all_lines_in_set = [line for group in new_set for line in group]
                center1 = DxfModifier.calculate_group_center(all_lines_in_set)
                center2 = DxfModifier.calculate_group_center(initial_groups[j])

                if center1.distance(center2) < DxfModifier.CLUSTER_DISTANCE_THRESHOLD:
                    new_set.append(initial_groups[j])
                    clustered_group_indices.add(j)

            sets.append(new_set)

        return sets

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

    @staticmethod
    def find_escalators_by_handrail(all_lines: List) -> List[List]:
        """에스컬레이터 손잡이 기반 에스컬레이터 감지"""
        escalator_groups = []

        potential_handrails = [
            line for line in all_lines
            if abs(DxfModifier.get_line_length(line) - DxfModifier.ESCALATOR_HANDRAIL_LENGTH)
            < DxfModifier.HANDRAIL_LENGTH_TOLERANCE
        ]

        print(f"길이 {DxfModifier.ESCALATOR_HANDRAIL_LENGTH}±{DxfModifier.HANDRAIL_LENGTH_TOLERANCE}에 "
              f"해당하는 손잡이 후보: {len(potential_handrails)}개")

        for handrail in potential_handrails:
            steps = DxfModifier.find_perpendicular_steps(handrail, all_lines)

            if len(steps) >= DxfModifier.MIN_LINES_IN_STAIR_GROUP:
                print(f"손잡이 기반 에스컬레이터: {len(steps)}개 계단 발견")
                escalator_groups.append(steps)

        return escalator_groups

    @staticmethod
    def find_perpendicular_steps(handrail, all_lines: List) -> List:
        """손잡이에 수직인 계단 찾기"""
        steps = []

        handrail_direction = DxfModifier.get_line_direction(handrail)
        handrail_mid = DxfModifier.get_line_midpoint(handrail)
        search_distance = 3000.0

        for line in all_lines:
            if line == handrail:
                continue

            line_mid = DxfModifier.get_line_midpoint(line)

            if handrail_mid.distance(line_mid) > search_distance:
                continue

            line_direction = DxfModifier.get_line_direction(line)
            dot_product = abs(handrail_direction.dot(line_direction))
            perpendicular_threshold = math.sin(DxfModifier.HANDRAIL_PERPENDICULAR_TOLERANCE * math.pi / 180.0)

            if dot_product < perpendicular_threshold:
                steps.append(line)

        return steps

    @staticmethod
    def find_stairs_by_pattern(pattern_lines: List) -> List[List]:
        """패턴 레이어에서 계단 찾기"""
        stair_groups = []
        if not pattern_lines:
            return stair_groups

        visited_lines = set()

        for line in pattern_lines:
            if line in visited_lines:
                continue

            current_group = []
            queue = deque([line])
            visited_lines.add(line)

            while queue:
                current_line = queue.popleft()
                current_group.append(current_line)

                for potential_neighbor in pattern_lines:
                    if potential_neighbor in visited_lines:
                        continue

                    if DxfModifier.is_pattern_neighbor(current_line, potential_neighbor):
                        visited_lines.add(potential_neighbor)
                        queue.append(potential_neighbor)

            if len(current_group) >= DxfModifier.MIN_LINES_IN_STAIR_GROUP:
                print(f"패턴 레이어에서 {len(current_group)}개 선분으로 구성된 계단 그룹 발견")
                stair_groups.append(current_group)

        return stair_groups

    @staticmethod
    def is_pattern_neighbor(line1, line2) -> bool:
        """패턴 선분이 이웃인지 확인"""
        dir1 = DxfModifier.get_line_direction(line1)
        dir2 = DxfModifier.get_line_direction(line2)

        tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0
        if not DxfModifier.are_parallel(dir1, dir2, tolerance_rad):
            return False

        mid1 = DxfModifier.get_line_midpoint(line1)
        mid2 = DxfModifier.get_line_midpoint(line2)

        return mid1.distance(mid2) < DxfModifier.NEIGHBOR_DISTANCE_THRESHOLD * 2.0

    @staticmethod
    def find_escalators_by_dual_handrails(all_lines: List) -> List[List]:
        """양쪽 손잡이로 에스컬레이터 찾기"""
        escalator_groups = []

        potential_handrails = [
            line for line in all_lines
            if DxfModifier.get_line_length(line) >= DxfModifier.MIN_HANDRAIL_LENGTH
        ]

        print(f"길이 {DxfModifier.MIN_HANDRAIL_LENGTH}mm 이상의 잠재적 손잡이: {len(potential_handrails)}개")

        used_handrails = set()

        for i in range(len(potential_handrails)):
            if potential_handrails[i] in used_handrails:
                continue

            for j in range(i + 1, len(potential_handrails)):
                if potential_handrails[j] in used_handrails:
                    continue

                handrail1 = potential_handrails[i]
                handrail2 = potential_handrails[j]

                if DxfModifier.are_two_handrails_parallel(handrail1, handrail2):
                    steps_between = DxfModifier.find_steps_between_handrails(handrail1, handrail2, all_lines)

                    if len(steps_between) >= DxfModifier.MIN_LINES_IN_STAIR_GROUP:
                        print(f"양쪽 손잡이 사이에서 {len(steps_between)}개 계단으로 구성된 에스컬레이터 발견")
                        escalator_groups.append(steps_between)

                        used_handrails.add(handrail1)
                        used_handrails.add(handrail2)
                        break

        return escalator_groups

    @staticmethod
    def are_two_handrails_parallel(handrail1, handrail2) -> bool:
        """두 손잡이가 평행한지 확인"""
        dir1 = DxfModifier.get_line_direction(handrail1)
        dir2 = DxfModifier.get_line_direction(handrail2)

        tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0
        if not DxfModifier.are_parallel(dir1, dir2, tolerance_rad):
            return False

        mid1 = DxfModifier.get_line_midpoint(handrail1)
        mid2 = DxfModifier.get_line_midpoint(handrail2)

        distance = mid1.distance(mid2)
        return DxfModifier.MIN_HANDRAIL_DISTANCE <= distance <= DxfModifier.MAX_HANDRAIL_DISTANCE

    @staticmethod
    def find_steps_between_handrails(handrail1, handrail2, all_lines: List) -> List:
        """두 손잡이 사이의 계단 찾기"""
        steps = []

        mid1 = DxfModifier.get_line_midpoint(handrail1)
        mid2 = DxfModifier.get_line_midpoint(handrail2)
        handrail_dir = DxfModifier.get_line_direction(handrail1)

        for line in all_lines:
            if line == handrail1 or line == handrail2:
                continue

            line_mid = DxfModifier.get_line_midpoint(line)

            if DxfModifier.is_point_between_handrails(line_mid, mid1, mid2):
                line_dir = DxfModifier.get_line_direction(line)
                tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0

                if DxfModifier.are_parallel(handrail_dir, line_dir, tolerance_rad):
                    steps.append(line)

        return steps

    @staticmethod
    def is_point_between_handrails(point: Vec2, handrail1_mid: Vec2, handrail2_mid: Vec2) -> bool:
        """점이 두 손잡이 사이에 있는지 확인"""
        handrail_vector = handrail2_mid - handrail1_mid
        point_vector = point - handrail1_mid

        handrail_length_sq = handrail_vector.dot(handrail_vector)
        if handrail_length_sq == 0:
            return False

        projection = point_vector.dot(handrail_vector) / handrail_length_sq

        if projection < 0 or projection > 1:
            return False

        projected_point = handrail1_mid + handrail_vector * projection
        distance_to_line = point.distance(projected_point)

        return distance_to_line < DxfModifier.MAX_HANDRAIL_DISTANCE

    @staticmethod
    def find_escalators_by_shorter_handrails(all_lines: List) -> List[List]:
        """더 짧은 손잡이로 에스컬레이터 찾기"""
        escalator_groups = []

        shorter_handrails = [
            line for line in all_lines
            if DxfModifier.SHORTER_HANDRAIL_LENGTH <= DxfModifier.get_line_length(line) < DxfModifier.MIN_HANDRAIL_LENGTH
        ]

        print(f"길이 {DxfModifier.SHORTER_HANDRAIL_LENGTH}-{DxfModifier.MIN_HANDRAIL_LENGTH}mm 범위의 "
              f"짧은 손잡이 후보: {len(shorter_handrails)}개")

        used_handrails = set()

        for i in range(len(shorter_handrails)):
            if shorter_handrails[i] in used_handrails:
                continue

            for j in range(i + 1, len(shorter_handrails)):
                if shorter_handrails[j] in used_handrails:
                    continue

                handrail1 = shorter_handrails[i]
                handrail2 = shorter_handrails[j]

                if DxfModifier.are_shorter_handrails_parallel(handrail1, handrail2):
                    steps_between = DxfModifier.find_steps_between_handrails(handrail1, handrail2, all_lines)

                    if len(steps_between) >= DxfModifier.MIN_LINES_IN_STAIR_GROUP:
                        print(f"짧은 손잡이 사이에서 {len(steps_between)}개 계단으로 구성된 에스컬레이터 발견")
                        escalator_groups.append(steps_between)

                        used_handrails.add(handrail1)
                        used_handrails.add(handrail2)
                        break

        return escalator_groups

    @staticmethod
    def are_shorter_handrails_parallel(handrail1, handrail2) -> bool:
        """더 짧은 손잡이가 평행한지 확인"""
        dir1 = DxfModifier.get_line_direction(handrail1)
        dir2 = DxfModifier.get_line_direction(handrail2)

        tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0
        if not DxfModifier.are_parallel(dir1, dir2, tolerance_rad):
            return False

        mid1 = DxfModifier.get_line_midpoint(handrail1)
        mid2 = DxfModifier.get_line_midpoint(handrail2)

        distance = mid1.distance(mid2)
        return (DxfModifier.MIN_HANDRAIL_DISTANCE * 0.7 <= distance <=
                DxfModifier.MAX_HANDRAIL_DISTANCE * 0.8)

    @staticmethod
    def find_simplified_escalators(all_lines: List) -> List[List]:
        """간소화된 에스컬레이터 찾기"""
        escalator_groups = []

        long_handrails = [
            line for line in all_lines
            if DxfModifier.get_line_length(line) >= DxfModifier.SHORTER_HANDRAIL_LENGTH
        ]

        print(f"간소화된 에스컬레이터용 긴 손잡이 후보: {len(long_handrails)}개")

        used_handrails = set()

        for handrail in long_handrails:
            if handrail in used_handrails:
                continue

            nearby_parallel_lines = DxfModifier.find_nearby_parallel_lines(handrail, all_lines)

            if (DxfModifier.MIN_STEPS_FOR_SIMPLIFIED_ESCALATOR <= len(nearby_parallel_lines) <=
                DxfModifier.MAX_STEPS_FOR_SIMPLIFIED_ESCALATOR):
                print(f"간소화된 에스컬레이터: 손잡이 근처 {len(nearby_parallel_lines)}개 계단 발견")
                escalator_groups.append(nearby_parallel_lines)
                used_handrails.add(handrail)

        return escalator_groups

    @staticmethod
    def find_nearby_parallel_lines(handrail, all_lines: List) -> List:
        """손잡이 근처의 평행한 선분 찾기"""
        parallel_lines = []

        handrail_dir = DxfModifier.get_line_direction(handrail)
        handrail_mid = DxfModifier.get_line_midpoint(handrail)
        search_radius = 1500.0

        for line in all_lines:
            if line == handrail:
                continue

            line_mid = DxfModifier.get_line_midpoint(line)

            if handrail_mid.distance(line_mid) > search_radius:
                continue

            line_dir = DxfModifier.get_line_direction(line)
            tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0

            if DxfModifier.are_parallel(handrail_dir, line_dir, tolerance_rad):
                parallel_lines.append(line)

        return parallel_lines

    @staticmethod
    def find_stairs_by_specific_length(all_lines: List) -> List[List]:
        """특정 길이(3550.0001mm)로 계단 찾기"""
        stair_groups = []

        target_length = 3550.0001
        length_tolerance = 1.0
        min_parallel_lines = 10

        candidate_lines = [
            line for line in all_lines
            if abs(DxfModifier.get_line_length(line) - target_length) < length_tolerance
        ]

        print(f"길이 {target_length}±{length_tolerance}mm에 해당하는 선분: {len(candidate_lines)}개")

        if not candidate_lines:
            return stair_groups

        visited_lines = set()

        for line in candidate_lines:
            if line in visited_lines:
                continue

            parallel_group = []
            queue = deque([line])
            visited_lines.add(line)

            while queue:
                current_line = queue.popleft()
                parallel_group.append(current_line)

                for potential_neighbor in candidate_lines:
                    if potential_neighbor in visited_lines:
                        continue

                    if DxfModifier.is_neighbor(current_line, potential_neighbor):
                        visited_lines.add(potential_neighbor)
                        queue.append(potential_neighbor)

            if len(parallel_group) >= min_parallel_lines:
                print(f"3550.0001mm 선분 {len(parallel_group)}개로 구성된 계단 그룹 발견")
                stair_groups.append(parallel_group)

        return stair_groups

    @staticmethod
    def find_escalators_by_specific_length(all_lines: List) -> List[List]:
        """특정 길이(1005.0000mm)로 에스컬레이터 찾기"""
        escalator_groups = []

        target_length = 1005.0000
        divider_length = 10176.0
        length_tolerance = 1.0
        min_lines_per_group = 4
        max_lines_per_group = 7
        pair_distance_min = 1000.0
        pair_distance_max = 3000.0

        candidate_lines = [
            line for line in all_lines
            if abs(DxfModifier.get_line_length(line) - target_length) < length_tolerance
        ]

        divider_lines = [
            line for line in all_lines
            if abs(DxfModifier.get_line_length(line) - divider_length) < length_tolerance * 5.0
        ]

        print(f"길이 {target_length}±{length_tolerance}mm에 해당하는 선분: {len(candidate_lines)}개")
        print(f"길이 {divider_length}±{length_tolerance * 5.0}mm 에스컬레이터 구분선: {len(divider_lines)}개")

        if not candidate_lines:
            return escalator_groups

        visited_lines = set()
        individual_groups = []

        for line in candidate_lines:
            if line in visited_lines:
                continue

            parallel_group = []
            queue = deque([line])
            visited_lines.add(line)

            while queue:
                current_line = queue.popleft()
                parallel_group.append(current_line)

                for potential_neighbor in candidate_lines:
                    if potential_neighbor in visited_lines:
                        continue

                    dir1 = DxfModifier.get_line_direction(current_line)
                    dir2 = DxfModifier.get_line_direction(potential_neighbor)
                    tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0

                    if not DxfModifier.are_parallel(dir1, dir2, tolerance_rad):
                        continue

                    mid1 = DxfModifier.get_line_midpoint(current_line)
                    mid2 = DxfModifier.get_line_midpoint(potential_neighbor)

                    if mid1.distance(mid2) < DxfModifier.NEIGHBOR_DISTANCE_THRESHOLD * 0.5:
                        visited_lines.add(potential_neighbor)
                        queue.append(potential_neighbor)

            if min_lines_per_group <= len(parallel_group) <= max_lines_per_group:
                individual_groups.append(parallel_group)

        print(f"1005.0000mm 선분으로 구성된 개별 그룹: {len(individual_groups)}개")

        # 구분선 기반 에스컬레이터 찾기
        used_candidate_lines = set()

        for divider in divider_lines:
            divider_dir = DxfModifier.get_line_direction(divider)
            divider_mid = DxfModifier.get_line_midpoint(divider)

            perpendicular_lines = []
            search_distance = 2000.0

            for line in candidate_lines:
                if line in used_candidate_lines:
                    continue

                line_mid = DxfModifier.get_line_midpoint(line)

                if divider_mid.distance(line_mid) > search_distance:
                    continue

                line_dir = DxfModifier.get_line_direction(line)
                dot_product = abs(divider_dir.dot(line_dir))
                perpendicular_threshold = math.sin(10.0 * math.pi / 180.0)

                if dot_product < perpendicular_threshold:
                    perpendicular_lines.append(line)

            if len(perpendicular_lines) >= min_lines_per_group * 2:
                print(f"구분선 기반 에스컬레이터 발견: {len(perpendicular_lines)}개 선분")
                escalator_groups.append(perpendicular_lines)

                for line in perpendicular_lines:
                    used_candidate_lines.add(line)

        # 그룹 쌍 찾기
        used_groups = set()

        for i, group in enumerate(individual_groups):
            if any(line in used_candidate_lines for line in group):
                used_groups.add(i)

        for i in range(len(individual_groups)):
            if i in used_groups:
                continue

            for j in range(i + 1, len(individual_groups)):
                if j in used_groups:
                    continue

                group1 = individual_groups[i]
                group2 = individual_groups[j]

                center1 = DxfModifier.calculate_group_center(group1)
                center2 = DxfModifier.calculate_group_center(group2)
                distance = center1.distance(center2)

                if pair_distance_min <= distance <= pair_distance_max:
                    dir1 = DxfModifier.get_line_direction(group1[0])
                    dir2 = DxfModifier.get_line_direction(group2[0])
                    tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0

                    if DxfModifier.are_parallel(dir1, dir2, tolerance_rad):
                        combined_group = group1 + group2

                        print(f"1005.0000mm 선분 에스컬레이터 쌍 발견: 그룹1({len(group1)}개) + 그룹2({len(group2)}개)")
                        escalator_groups.append(combined_group)

                        used_groups.add(i)
                        used_groups.add(j)
                        break

        return escalator_groups


if __name__ == "__main__":
    DxfModifier.main()
