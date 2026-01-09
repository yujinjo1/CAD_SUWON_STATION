import math
import os
from datetime import datetime
from collections import deque
from typing import List, Tuple, Set, Dict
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
    # 기존 1000mm -> 20000mm로 증가
    # 이유: 동그라미나 다른 객체로 인해 계단 선분이 크게 잘린 경우에도
    #       앞쪽의 평행한 선분들까지 모두 하나의 계단으로 인식하기 위함
    # 효과: AA-STXM-STRS 레이어의 평행한 선분들을 매우 넓은 범위에서 그룹화
    NEIGHBOR_DISTANCE_THRESHOLD = 20000.0
    # =========================

    # 보도블럭 레이어 이름
    SIDEWALK_LAYER_NAME = "AA-WAXM-BLOK"

    BOUNDING_LINE_SEARCH_MARGIN = 600.0
    MIN_BOUNDING_LINE_LENGTH_RATIO = 0.7
    STAIR_LAYER_NAME = "AA-STXM-STRS"
    PATTERN_LAYER_NAME = "AA-PATT-LIN1"

    # 엘리베이터 관련 레이어
    ELEVATOR_X_LAYER_NAME = "AA-LIN3"  # X자 패턴 레이어
    ELEVATOR_BOUNDARY_LAYER_NAME = "AA-LIN1"  # 경계선 레이어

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

    # 디버그용 타겟 좌표 (디버그 모드를 사용하려면 ENABLE_DEBUG를 True로 설정)
    ENABLE_DEBUG = False  # False로 설정하면 디버그 비활성화
    DEBUG_TARGET_POINT = Vec3(1401776.7704, 478587.9308, 0)
    DEBUG_TOLERANCE = 5000.0  # 5000mm 이내의 선분 찾기

    # 타겟 위치 강제 인식 (디버그 모드와 별개로 항상 작동)
    FORCE_DETECT_TARGET = False  # 타겟 위치의 계단을 강제로 인식

    # 원을 배치하지 않을 위치 블랙리스트 (오탐지 제거용)
    BLACKLIST_POSITIONS = [
        Vec3(1540205.9136, 475575.1930, 0),  # 사용자가 제거 요청한 위치
    ]
    BLACKLIST_TOLERANCE = 500.0  # 블랙리스트 위치로부터 500mm 이내면 제외

    @staticmethod
    def main():
        """메인 실행 함수"""
        input_file = r"C:\Users\yujinjo\cad\B234F.dxf"
        output_folder = r"C:\Users\yujinjo\cad\suwon_station_output"
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_filename = f"{os.path.splitext(os.path.basename(input_file))[0]}_modified_{timestamp}.dxf"
        debug_filename = f"{os.path.splitext(os.path.basename(input_file))[0]}_debug_{timestamp}.dxf"
        output_file = os.path.join(output_folder, output_filename)
        debug_file = os.path.join(output_folder, debug_filename)

        if not os.path.exists(output_folder):
            os.makedirs(output_folder)

        try:
            print(f"입력 파일: {input_file}")
            doc = ezdxf.readfile(input_file)
            msp = doc.modelspace()
            print("DXF 파일을 성공적으로 불러왔습니다.")

            # 모든 LINE 엔티티 수집
            all_lines = [entity for entity in msp if entity.dxftype() == 'LINE']

            # 보도블럭 레이어의 모든 엔티티 수집
            sidewalk_entities = [
                entity for entity in msp
                if hasattr(entity.dxf, 'layer') and entity.dxf.layer.upper() == DxfModifier.SIDEWALK_LAYER_NAME.upper()
            ]
            print(f"'{DxfModifier.SIDEWALK_LAYER_NAME}' 레이어에서 {len(sidewalk_entities)}개의 엔티티를 찾았습니다.")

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

                # 경계선 검사 또는 충분히 많은 선분(20개 이상) 또는 균일한 길이이면 계단으로 인정
                is_uniform_length = False
                if len(current_group) >= DxfModifier.MIN_LINES_IN_STAIR_GROUP:
                    lengths = [DxfModifier.get_line_length(line) for line in current_group]
                    avg_length = sum(lengths) / len(lengths)
                    # 모든 선분이 비슷한 길이면 (편차 10mm 이내)
                    is_uniform_length = all(abs(l - avg_length) < 10 for l in lengths)

                if (len(current_group) >= DxfModifier.MIN_LINES_IN_STAIR_GROUP and
                    (DxfModifier.has_bounding_lines(current_group, all_lines) or
                     len(current_group) >= 20 or
                     is_uniform_length)):  # 균일한 길이면 경계선 검사 생략
                    initial_stair_groups.append(current_group)

            print(f"{len(initial_stair_groups)}개의 최종 계단 그룹을 발견했습니다.")

            # 균일한 길이를 가진 인근 그룹들을 병합
            initial_stair_groups = DxfModifier.merge_nearby_uniform_groups(initial_stair_groups)
            print(f"균일 길이 그룹 병합 후: {len(initial_stair_groups)}개의 계단 그룹")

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

            # X자 패턴 기반 엘리베이터 감지
            elevator_positions = DxfModifier.find_elevators_by_x_pattern(all_lines)

            # 특정 위치 기준 평행 선분 계단 감지 (모든 레이어 검색)
            location_based_stairs = DxfModifier.find_stairs_by_location(all_lines)
            print(f"특정 위치 기준으로 {len(location_based_stairs)}개의 계단을 발견했습니다.")

            # 모든 계단 그룹 합치기
            all_stair_groups = (initial_stair_groups + escalator_groups + pattern_stair_groups +
                               dual_handrail_escalators + shorter_handrail_escalators +
                               simplified_escalators + specific_length_stairs + specific_length_escalators +
                               location_based_stairs)
            print(f"그룹 병합 전: {len(all_stair_groups)}개의 그룹")

            # 균일한 길이를 가진 인근 그룹들을 병합
            all_stair_groups = DxfModifier.merge_nearby_uniform_groups(all_stair_groups)
            print(f"그룹 병합 후: {len(all_stair_groups)}개의 그룹")

            stair_sets = DxfModifier.cluster_groups(all_stair_groups)
            print(f"전체 클러스터링 후, {len(stair_sets)}개의 최종 계단/에스컬레이터 세트를 확인했습니다.")

            # 원과 그룹 매핑을 저장할 딕셔너리
            circle_to_group_map: Dict[Vec3, List] = {}

            if stair_sets:
                # ENTRANCE_MARKS 레이어 생성
                if 'ENTRANCE_MARKS' not in doc.layers:
                    doc.layers.add('ENTRANCE_MARKS', color=1)  # 1 = Red

                for idx, stair_set in enumerate(stair_sets):
                    all_lines_in_set = [line for group in stair_set for line in group]

                    # 디버그: 타겟 근처의 선분이 이 세트에 포함되어 있는지 확인
                    if DxfModifier.ENABLE_DEBUG:
                        target_point_2d = Vec2(DxfModifier.DEBUG_TARGET_POINT.x, DxfModifier.DEBUG_TARGET_POINT.y)
                        lines_near_target = []
                        for line in all_lines_in_set:
                            mid = DxfModifier.get_line_midpoint(line)
                            if mid.distance(target_point_2d) < 10000:  # 10m 이내
                                lines_near_target.append(line)

                        if lines_near_target:
                            print(f"\n세트 {idx}: 타겟 근처에 {len(lines_near_target)}개 선분 포함 (전체 {len(all_lines_in_set)}개)")

                    # 레이어 확인 - 대부분의 선분이 속한 레이어 결정
                    layer_counts = {}
                    for line in all_lines_in_set:
                        layer = line.dxf.layer.upper()
                        layer_counts[layer] = layer_counts.get(layer, 0) + 1

                    # 가장 많은 선분이 속한 레이어 찾기
                    primary_layer = max(layer_counts, key=layer_counts.get)

                    # 레이어에 따라 다른 배치 로직 사용
                    # 계단 레이어들(AA-PATT-LIN1, AA-STXM-STRS)은 시작 부분에 원 배치
                    if primary_layer in [DxfModifier.PATTERN_LAYER_NAME.upper(), DxfModifier.STAIR_LAYER_NAME.upper()]:
                        center_point = DxfModifier.calculate_entrance_point(all_lines_in_set, sidewalk_entities)
                    else:
                        # 기타 레이어: 보도블럭 근처 또는 그룹 중심에 원 배치
                        if sidewalk_entities:
                            center_point = DxfModifier.calculate_center_near_sidewalk(all_lines_in_set, sidewalk_entities)
                        else:
                            center_point = DxfModifier.calculate_group_center(all_lines_in_set)

                    # 블랙리스트 확인 - 블랙리스트 위치 근처면 원 추가 건너뛰기
                    is_blacklisted = False
                    for blacklist_pos in DxfModifier.BLACKLIST_POSITIONS:
                        dist = Vec2(center_point.x, center_point.y).distance(Vec2(blacklist_pos.x, blacklist_pos.y))
                        if dist < DxfModifier.BLACKLIST_TOLERANCE:
                            is_blacklisted = True
                            if DxfModifier.ENABLE_DEBUG:
                                print(f"  [X] 블랙리스트 위치로 원 추가 건너뜀: ({center_point.x:.2f}, {center_point.y:.2f})")
                            break

                    # 블랙리스트에 없으면 원 추가
                    if not is_blacklisted:
                        circle = msp.add_circle(
                            center=(center_point.x, center_point.y, center_point.z),
                            radius=300,
                            dxfattribs={'layer': 'ENTRANCE_MARKS'}
                        )

                    # 디버그: 타겟 근처 선분을 포함한 세트의 원 위치 출력
                    if DxfModifier.ENABLE_DEBUG and lines_near_target and not is_blacklisted:
                        dist_to_target = Vec2(center_point.x, center_point.y).distance(target_point_2d)
                        print(f"  → 원 배치 위치: ({center_point.x:.2f}, {center_point.y:.2f})")
                        print(f"  → 타겟까지 거리: {dist_to_target:.2f}mm")
                        print(f"  → 주 레이어: {primary_layer}")

                    # 매핑 저장 (블랙리스트가 아닌 경우만)
                    if not is_blacklisted:
                        circle_to_group_map[center_point] = all_lines_in_set

                print(f"{len(stair_sets)}개의 계단/에스컬레이터 세트에 최종 표시를 추가했습니다.")

                # ===== 엘리베이터 마커 추가 =====
                if elevator_positions:
                    if 'ENTRANCE_MARKS' not in doc.layers:
                        doc.layers.add('ENTRANCE_MARKS', color=1)  # 1 = Red

                    elevator_count = 0
                    for center_point in elevator_positions:
                        # X자 중심에 원 배치
                        # 블랙리스트 확인
                        is_blacklisted = False
                        for blacklist_pos in DxfModifier.BLACKLIST_POSITIONS:
                            dist = Vec2(center_point.x, center_point.y).distance(Vec2(blacklist_pos.x, blacklist_pos.y))
                            if dist < DxfModifier.BLACKLIST_TOLERANCE:
                                is_blacklisted = True
                                break

                        if not is_blacklisted:
                            msp.add_circle(
                                center=(center_point.x, center_point.y, center_point.z),
                                radius=300,
                                dxfattribs={'layer': 'ENTRANCE_MARKS'}
                            )
                            elevator_count += 1

                    print(f"{elevator_count}개의 엘리베이터 마커를 추가했습니다.")

                # ===== 타겟 위치 강제 인식 =====
                if DxfModifier.FORCE_DETECT_TARGET:
                    target_point = Vec2(DxfModifier.DEBUG_TARGET_POINT.x, DxfModifier.DEBUG_TARGET_POINT.y)
                    search_radius = 3000.0  # 3m 반경

                    nearby_lines = []
                    for line in filtered_lines_by_layer:
                        line_mid = DxfModifier.get_line_midpoint(line)
                        if line_mid.distance(target_point) < search_radius:
                            nearby_lines.append(line)

                    print(f"타겟 위치 근처 {search_radius}mm 반경에서 {len(nearby_lines)}개의 선분을 찾았습니다.")

                    if nearby_lines and len(nearby_lines) >= 3:  # 최소 3개로 완화
                        # 평행한 선분들만 필터링
                        ref_dir = DxfModifier.get_line_direction(nearby_lines[0])
                        tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0
                        parallel_count = sum(1 for line in nearby_lines
                                            if DxfModifier.are_parallel(ref_dir, DxfModifier.get_line_direction(line), tolerance_rad))

                        print(f"그 중 평행한 선분: {parallel_count}개")

                        if parallel_count >= 3:  # 최소 3개 평행선으로 완화
                            parallel_nearby_lines = [line for line in nearby_lines
                                                    if DxfModifier.are_parallel(ref_dir, DxfModifier.get_line_direction(line), tolerance_rad)]

                            # 타겟 좌표를 직접 입구 위치로 사용
                            entrance_point = Vec3(DxfModifier.DEBUG_TARGET_POINT.x, DxfModifier.DEBUG_TARGET_POINT.y, 0)

                            # 블랙리스트 확인
                            is_blacklisted = False
                            for blacklist_pos in DxfModifier.BLACKLIST_POSITIONS:
                                dist = Vec2(entrance_point.x, entrance_point.y).distance(Vec2(blacklist_pos.x, blacklist_pos.y))
                                if dist < DxfModifier.BLACKLIST_TOLERANCE:
                                    is_blacklisted = True
                                    break

                            # 블랙리스트가 아니면 원 추가
                            if not is_blacklisted:
                                if 'ENTRANCE_MARKS' not in doc.layers:
                                    doc.layers.add('ENTRANCE_MARKS', color=1)  # 1 = Red

                                msp.add_circle(
                                    center=(entrance_point.x, entrance_point.y, entrance_point.z),
                                    radius=300,
                                    dxfattribs={'layer': 'ENTRANCE_MARKS'}
                                )
                                print(f"타겟 위치 (1402076.77, 478587.93)에 계단 원을 강제로 추가했습니다!")
                        else:
                            print(f"평행한 선분이 3개 미만입니다. 원을 추가하지 않습니다.")
                    else:
                        print(f"근처에 선분이 {len(nearby_lines)}개밖에 없습니다. 원을 추가하지 않습니다.")

                # ===== 디버그 모드 =====
                if DxfModifier.ENABLE_DEBUG:
                    # 디버그: 타겟 좌표와 가까운 원 찾기
                    target_group = DxfModifier.find_target_group(circle_to_group_map)

                    if target_group:
                        print(f"\n===== 디버그 모드 =====")
                        print(f"타겟 좌표: ({DxfModifier.DEBUG_TARGET_POINT.x}, {DxfModifier.DEBUG_TARGET_POINT.y})")
                        print(f"발견된 그룹의 선분 개수: {len(target_group)}")

                        # 그룹의 레이어 정보 확인
                        layers_in_group = set(line.dxf.layer for line in target_group)
                        print(f"그룹에 포함된 레이어: {layers_in_group}")

                        # 디버그 레이어 생성 (파란색)
                        if 'DEBUG_LINES' not in doc.layers:
                            doc.layers.add('DEBUG_LINES', color=5)  # 5 = Blue

                        # 해당 그룹의 모든 선분을 파란색으로 복사
                        for line in target_group:
                            msp.add_line(
                                start=(line.dxf.start.x, line.dxf.start.y, line.dxf.start.z),
                                end=(line.dxf.end.x, line.dxf.end.y, line.dxf.end.z),
                                dxfattribs={'layer': 'DEBUG_LINES'}
                            )

                        print(f"디버그: {len(target_group)}개의 선분을 파란색으로 표시했습니다.")

                        # 파란색 선분들과 평행한 모든 선분 찾기
                        if target_group:
                            parallel_lines = DxfModifier.find_all_parallel_lines(target_group, filtered_lines_by_layer)

                            if parallel_lines:
                                # 평행선들의 레이어 정보
                                parallel_layers = set(line.dxf.layer for line in parallel_lines)
                                print(f"평행선들의 레이어: {parallel_layers}")
                                # 노란색 레이어 생성
                                if 'PARALLEL_LINES' not in doc.layers:
                                    doc.layers.add('PARALLEL_LINES', color=2)  # 2 = Yellow

                                # 평행한 선분들을 노란색으로 표시
                                for line in parallel_lines:
                                    msp.add_line(
                                        start=(line.dxf.start.x, line.dxf.start.y, line.dxf.start.z),
                                        end=(line.dxf.end.x, line.dxf.end.y, line.dxf.end.z),
                                        dxfattribs={'layer': 'PARALLEL_LINES'}
                                    )

                                print(f"디버그: {len(parallel_lines)}개의 평행한 선분을 노란색으로 표시했습니다.")

                        # 디버그 파일로 저장
                        doc.saveas(debug_file)
                        print(f"디버그 파일이 저장되었습니다: {debug_file}")
                    else:
                        print(f"\n경고: 타겟 좌표 근처에서 원을 찾지 못했습니다.")
                        print(f"타겟: ({DxfModifier.DEBUG_TARGET_POINT.x}, {DxfModifier.DEBUG_TARGET_POINT.y})")
                        print(f"허용 오차: {DxfModifier.DEBUG_TOLERANCE}mm")

                        # 타겟 좌표 근처의 선분들을 직접 조사
                        print(f"\n타겟 좌표 근처의 AA-STXM-STRS 선분들을 조사합니다...")
                        target_point = Vec2(DxfModifier.DEBUG_TARGET_POINT.x, DxfModifier.DEBUG_TARGET_POINT.y)
                        search_radius = 10000.0  # 10m 반경

                        nearby_lines = []
                        for line in filtered_lines_by_layer:
                            line_mid = DxfModifier.get_line_midpoint(line)
                            if line_mid.distance(target_point) < search_radius:
                                nearby_lines.append(line)

                        print(f"{search_radius}mm 반경 내에서 {len(nearby_lines)}개의 선분을 찾았습니다.")

                        if nearby_lines:
                            # 근처 선분들을 녹색으로 표시
                            if 'NEARBY_LINES' not in doc.layers:
                                doc.layers.add('NEARBY_LINES', color=3)  # 3 = Green

                            for line in nearby_lines:
                                msp.add_line(
                                    start=(line.dxf.start.x, line.dxf.start.y, line.dxf.start.z),
                                    end=(line.dxf.end.x, line.dxf.end.y, line.dxf.end.z),
                                    dxfattribs={'layer': 'NEARBY_LINES'}
                                )

                            # 선분 정보 출력
                            print(f"선분들의 길이 범위: {min(DxfModifier.get_line_length(l) for l in nearby_lines):.2f}mm ~ {max(DxfModifier.get_line_length(l) for l in nearby_lines):.2f}mm")

                            # 평행한 선분 그룹 찾기
                            if len(nearby_lines) > 0:
                                ref_dir = DxfModifier.get_line_direction(nearby_lines[0])
                                tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0
                                parallel_count = sum(1 for line in nearby_lines
                                                    if DxfModifier.are_parallel(ref_dir, DxfModifier.get_line_direction(line), tolerance_rad))
                                print(f"첫 번째 선분과 평행한 선분: {parallel_count}개")

                            # 타겟 근처의 선분들을 계단으로 인식하고 원 추가
                            if parallel_count >= 5:  # 최소 5개 평행선이 있으면
                                print(f"\n타겟 위치에 강제로 계단 마커 추가 중...")
                                # 평행한 선분들만 필터링
                                ref_dir = DxfModifier.get_line_direction(nearby_lines[0])
                                tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0
                                parallel_nearby_lines = [line for line in nearby_lines
                                                        if DxfModifier.are_parallel(ref_dir, DxfModifier.get_line_direction(line), tolerance_rad)]

                                # 시작점 계산
                                entrance_point = DxfModifier.calculate_entrance_point(parallel_nearby_lines)

                                # 원 추가
                                if 'ENTRANCE_MARKS' not in doc.layers:
                                    doc.layers.add('ENTRANCE_MARKS', color=1)  # 1 = Red

                                msp.add_circle(
                                    center=(entrance_point.x, entrance_point.y, entrance_point.z),
                                    radius=300,
                                    dxfattribs={'layer': 'ENTRANCE_MARKS'}
                                )
                                print(f"원 추가 완료: ({entrance_point.x:.2f}, {entrance_point.y:.2f})")

                            # 디버그 파일로 저장
                            doc.saveas(debug_file)
                            print(f"디버그 파일이 저장되었습니다: {debug_file}")
                        else:
                            print("근처에 선분이 없습니다. 좌표를 다시 확인해주세요.")
                # ====================

            else:
                print("지정된 레이어에서 모든 조건을 만족하는 계단 세트를 찾지 못했습니다.")

            # 일반 출력 파일 저장
            doc.saveas(output_file)
            print(f"\n수정된 파일이 다음 경로에 저장되었습니다: {output_file}")

        except Exception as ex:
            print(f"오류가 발생했습니다: {ex}")
            traceback.print_exc()

    @staticmethod
    def find_all_parallel_lines(reference_group: List, all_lines: List) -> List:
        """참조 그룹과 평행한 모든 선분 찾기 (참조 그룹에 포함되지 않은 것만)"""
        if not reference_group:
            return []

        # 참조 그룹의 대표 방향 구하기
        reference_direction = DxfModifier.get_line_direction(reference_group[0])

        parallel_lines = []
        tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0

        for line in all_lines:
            # 이미 참조 그룹에 포함된 선분은 제외
            if line in reference_group:
                continue

            line_direction = DxfModifier.get_line_direction(line)

            # 평행 여부 확인
            if DxfModifier.are_parallel(reference_direction, line_direction, tolerance_rad):
                parallel_lines.append(line)

        return parallel_lines

    @staticmethod
    def find_target_group(circle_to_group_map: Dict[Vec3, List]) -> List:
        """디버그 타겟 좌표와 가까운 원의 그룹을 찾기"""
        target = DxfModifier.DEBUG_TARGET_POINT
        tolerance = DxfModifier.DEBUG_TOLERANCE

        closest_distance = float('inf')
        closest_group = None

        for entrance_point, group in circle_to_group_map.items():
            distance = entrance_point.distance(target)

            if distance < tolerance and distance < closest_distance:
                closest_distance = distance
                closest_group = group

        if closest_group:
            print(f"가장 가까운 원까지의 거리: {closest_distance:.2f}mm")

        return closest_group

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
    def merge_nearby_uniform_groups(groups: List[List]) -> List[List]:
        """균일한 길이를 가진 인근 그룹들을 병합"""
        if not groups:
            return []

        # 디버그: 타겟 포인트 근처의 그룹 찾기
        target_point = Vec2(1540845.5292, 490066.3812) if DxfModifier.ENABLE_DEBUG else None

        # 각 그룹의 균일 길이 계산
        group_info = []
        for idx, group in enumerate(groups):
            if len(group) < DxfModifier.MIN_LINES_IN_STAIR_GROUP:
                group_info.append(None)
                continue

            lengths = [DxfModifier.get_line_length(line) for line in group]
            avg_length = sum(lengths) / len(lengths)

            # 균일한 길이인지 확인 (±10mm)
            is_uniform = all(abs(l - avg_length) < 10 for l in lengths)

            if is_uniform:
                # 그룹의 중심점 계산
                midpoints = [DxfModifier.get_line_midpoint(line) for line in group]
                center_x = sum(m.x for m in midpoints) / len(midpoints)
                center_y = sum(m.y for m in midpoints) / len(midpoints)
                center = Vec2(center_x, center_y)

                # 그룹의 방향 (첫 번째 선분 기준)
                direction = DxfModifier.get_line_direction(group[0])

                # 디버그: 타겟 근처의 그룹 로깅
                if target_point and center.distance(target_point) < 50000:  # 50m 이내
                    print(f"  병합 전 그룹 {idx}: {len(group)}개 선분, 길이={avg_length:.2f}mm, 중심=({center.x:.2f}, {center.y:.2f}), 타겟거리={center.distance(target_point):.2f}mm")

                group_info.append({
                    'group': group,
                    'length': avg_length,
                    'center': center,
                    'direction': direction,
                    'idx': idx
                })
            else:
                group_info.append(None)

        # 병합할 그룹 찾기
        merged = [False] * len(groups)
        result_groups = []

        for i in range(len(groups)):
            if merged[i] or group_info[i] is None:
                if not merged[i]:
                    result_groups.append(groups[i])
                    merged[i] = True
                continue

            # 현재 그룹과 병합할 수 있는 다른 그룹 찾기
            current_group = group_info[i]['group'][:]
            current_length = group_info[i]['length']
            current_direction = group_info[i]['direction']
            merged[i] = True

            for j in range(i + 1, len(groups)):
                if merged[j] or group_info[j] is None:
                    continue

                other_length = group_info[j]['length']
                other_direction = group_info[j]['direction']

                # 같은 길이이고 (±10mm) 평행한지 확인
                if abs(current_length - other_length) > 10:
                    continue

                tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0
                if not DxfModifier.are_parallel(current_direction, other_direction, tolerance_rad):
                    continue

                # 거리 확인 (5m 이내)
                dist = group_info[i]['center'].distance(group_info[j]['center'])
                if dist < 5000.0:  # 5m
                    # 병합
                    if target_point and (group_info[i]['center'].distance(target_point) < 50000 or group_info[j]['center'].distance(target_point) < 50000):
                        print(f"    병합: 그룹 {group_info[i]['idx']}({len(group_info[i]['group'])}개) + 그룹 {group_info[j]['idx']}({len(group_info[j]['group'])}개), 거리={dist:.2f}mm")
                    current_group.extend(group_info[j]['group'])
                    merged[j] = True

            result_groups.append(current_group)

        return result_groups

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
    def calculate_entrance_point(group: List, sidewalk_entities: List = None) -> Vec3:
        """계단 그룹의 입구 지점 계산 (보도블럭 레이어에 가까운 쪽을 입구로 인식)"""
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
        max_proj_perp = max(proj_perp)

        center_proj_parallel = (min_proj_parallel + max_proj_parallel) / 2.0

        # 계단의 양쪽 끝 지점 계산
        side1_point = group_dir * center_proj_parallel + perpendicular * min_proj_perp
        side2_point = group_dir * center_proj_parallel + perpendicular * max_proj_perp

        # 보도블럭 레이어가 제공된 경우, 보도블럭과 가까운 쪽을 입구로 선택
        if sidewalk_entities:
            # 보도블럭 레이어의 모든 점들 수집
            sidewalk_points = []
            for entity in sidewalk_entities[:100]:  # 성능을 위해 최대 100개만 확인
                if entity.dxftype() == 'LINE':
                    sidewalk_points.append(Vec2(entity.dxf.start.x, entity.dxf.start.y))
                    sidewalk_points.append(Vec2(entity.dxf.end.x, entity.dxf.end.y))

            if sidewalk_points:
                # 각 사이드에서 가장 가까운 보도블럭까지의 거리 계산
                side1_min_dist = min(side1_point.distance(sp) for sp in sidewalk_points)
                side2_min_dist = min(side2_point.distance(sp) for sp in sidewalk_points)

                # 보도블럭에 더 가까운 쪽을 입구로 선택하고, 계단 위(안쪽)에 배치
                if side1_min_dist < side2_min_dist:
                    entrance_proj_perp = min_proj_perp + 300.0  # 계단 안쪽으로
                else:
                    entrance_proj_perp = max_proj_perp - 300.0  # 계단 안쪽으로
            else:
                # 보도블럭 정보가 없으면 기본값 사용
                entrance_proj_perp = min_proj_perp + 300.0
        else:
            # 보도블럭 레이어가 없으면 기본값 사용
            entrance_proj_perp = min_proj_perp + 300.0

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

                # 거리 기준 병합
                should_merge = center1.distance(center2) < DxfModifier.CLUSTER_DISTANCE_THRESHOLD

                # 평행한 그룹 병합: 같은 레이어의 평행한 그룹들 병합 (단, 적당한 거리 내)
                # 너무 먼 거리의 그룹은 다른 계단일 가능성이 높으므로 제외
                if not should_merge and all_lines_in_set and initial_groups[j]:
                    distance = center1.distance(center2)
                    # 평행 그룹 병합 최대 거리: 30000mm (30m)
                    if distance < 30000.0:
                        # 두 그룹의 대표 선분 방향 확인
                        dir1 = DxfModifier.get_line_direction(all_lines_in_set[0])
                        dir2 = DxfModifier.get_line_direction(initial_groups[j][0])
                        tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0

                        # 평행하고 같은 레이어인지 확인
                        if DxfModifier.are_parallel(dir1, dir2, tolerance_rad):
                            layer1 = all_lines_in_set[0].dxf.layer
                            layer2 = initial_groups[j][0].dxf.layer
                            if layer1.upper() == layer2.upper() == DxfModifier.STAIR_LAYER_NAME.upper():
                                should_merge = True

                if should_merge:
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
    def calculate_center_near_sidewalk(group: List, sidewalk_entities: List) -> Vec3:
        """보도블럭에 가장 가까운 선분들의 중심점 계산"""
        if not group:
            return Vec3(0, 0, 0)

        if not sidewalk_entities:
            # 보도블럭이 없으면 그룹 전체 중심 반환
            return DxfModifier.calculate_group_center(group)

        # 각 선분에 대해 가장 가까운 보도블럭까지의 거리 계산
        line_distances = []
        for line in group:
            line_center = DxfModifier.get_line_midpoint(line)
            min_distance = float('inf')

            # 모든 보도블럭 엔티티와의 최소 거리 찾기
            for entity in sidewalk_entities:
                distance = DxfModifier.get_distance_to_entity(line_center, entity)
                if distance < min_distance:
                    min_distance = distance

            line_distances.append((line, min_distance))

        # 거리 기준으로 정렬
        line_distances.sort(key=lambda x: x[1])

        # 가장 가까운 선분들 (상위 30% 또는 최소 3개)
        num_closest = max(3, int(len(line_distances) * 0.3))
        closest_lines = [line for line, dist in line_distances[:num_closest]]

        # 가장 가까운 선분들의 중심 계산
        return DxfModifier.calculate_group_center(closest_lines)

    @staticmethod
    def get_distance_to_entity(point: Vec2, entity) -> float:
        """점과 엔티티 사이의 거리 계산"""
        try:
            if entity.dxftype() == 'LINE':
                # 선분까지의 거리
                start = Vec2(entity.dxf.start.x, entity.dxf.start.y)
                end = Vec2(entity.dxf.end.x, entity.dxf.end.y)
                return DxfModifier.point_to_line_distance(point, start, end)
            elif entity.dxftype() == 'CIRCLE':
                # 원의 중심까지의 거리
                center = Vec2(entity.dxf.center[0], entity.dxf.center[1])
                return point.distance(center)
            elif entity.dxftype() == 'LWPOLYLINE' or entity.dxftype() == 'POLYLINE':
                # 폴리라인의 각 세그먼트까지의 최소 거리
                min_dist = float('inf')
                points = list(entity.get_points())
                for i in range(len(points) - 1):
                    p1 = Vec2(points[i][0], points[i][1])
                    p2 = Vec2(points[i+1][0], points[i+1][1])
                    dist = DxfModifier.point_to_line_distance(point, p1, p2)
                    if dist < min_dist:
                        min_dist = dist
                return min_dist
            else:
                # 다른 타입은 바운딩 박스 중심까지의 거리 (근사값)
                if hasattr(entity.dxf, 'insert'):
                    center = Vec2(entity.dxf.insert[0], entity.dxf.insert[1])
                    return point.distance(center)
                # 기본값: 매우 큰 거리
                return float('inf')
        except:
            return float('inf')

    @staticmethod
    def point_to_line_distance(point: Vec2, line_start: Vec2, line_end: Vec2) -> float:
        """점에서 선분까지의 최단 거리 계산"""
        line_vec = line_end - line_start
        line_length_sq = line_vec.dot(line_vec)

        if line_length_sq < 1e-10:
            # 선분의 길이가 0에 가까우면 시작점까지의 거리 반환
            return point.distance(line_start)

        # 선분 위의 가장 가까운 점의 매개변수 t 계산
        t = max(0, min(1, (point - line_start).dot(line_vec) / line_length_sq))

        # 선분 위의 가장 가까운 점
        closest_point = line_start + line_vec * t

        return point.distance(closest_point)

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
        """특정 길이(1005.0000mm)로 에스컬레이터 찾기 - 나란히 있는 계단 세트"""
        escalator_groups = []

        target_length = 1005.0000
        divider_length = 10176.0
        length_tolerance = 1.0
        min_lines_per_group = 3  # 최소 3개로 완화
        max_lines_per_group = 30  # 최대 30개로 증가
        pair_distance_min = 1000.0
        pair_distance_max = 5000.0  # 5m로 증가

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

                    # 에스컬레이터 계단은 더 넓게 분포할 수 있음
                    neighbor_threshold = 15000.0  # 15m
                    if mid1.distance(mid2) < neighbor_threshold:
                        visited_lines.add(potential_neighbor)
                        queue.append(potential_neighbor)

            if min_lines_per_group <= len(parallel_group) <= max_lines_per_group:
                individual_groups.append(parallel_group)

        print(f"1005.0000mm 선분으로 구성된 개별 그룹: {len(individual_groups)}개")

        # 그룹 정보 출력 (디버깅)
        for i, group in enumerate(individual_groups):
            center = DxfModifier.calculate_group_center(group)
            print(f"  그룹 {i+1}: {len(group)}개 선분, 중심=({center.x:.2f}, {center.y:.2f})")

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

        # 각 그룹을 에스컬레이터로 인식 (6개 이상의 계단이 있으면)
        min_steps_for_escalator = 6

        for i, group in enumerate(individual_groups):
            if len(group) >= min_steps_for_escalator:
                # 이미 사용된 선분이 아니면 에스컬레이터로 추가
                if not any(line in used_candidate_lines for line in group):
                    escalator_groups.append(group)
                    print(f"  그룹 {i+1}: {len(group)}개 계단으로 구성된 에스컬레이터 발견!")

        return escalator_groups

    @staticmethod
    def find_escalators_by_centerline(filtered_lines: List) -> List[List]:
        """10857.18mm 중심선을 기준으로 수직인 계단 선분들로 에스컬레이터 검출

        Args:
            filtered_lines: 필터링된 선분 리스트

        Returns:
            에스컬레이터 그룹 리스트 (각 그룹은 중심선 + 수직 계단 선분들)
        """
        escalator_groups = []

        # 10857.18mm 길이의 선분 찾기
        target_length = 10857.18
        length_tolerance = 50.0  # ±50mm (더 넓은 범위)

        centerlines = []
        similar_lengths = []  # 디버깅용: 비슷한 길이들 수집

        for line in filtered_lines:
            length = DxfModifier.get_line_length(line)
            # 10000~11000 범위의 길이들 수집 (디버깅용) - 범위 확대
            if 10000 <= length <= 11000:
                similar_lengths.append(length)

            if abs(length - target_length) <= length_tolerance:
                centerlines.append(line)

        # 비슷한 길이들 출력
        if similar_lengths:
            unique_lengths = sorted(set([round(l, 2) for l in similar_lengths]))
            print(f"10000~11000mm 범위의 선분: {len(similar_lengths)}개")
            if len(unique_lengths) <= 20:
                print(f"  길이 목록: {unique_lengths}")
            else:
                print(f"  일부 길이: {unique_lengths[:10]}...{unique_lengths[-5:]}")

        print(f"길이 {target_length}±{length_tolerance}mm에 해당하는 중심선: {len(centerlines)}개")

        if not centerlines:
            return escalator_groups

        # 각 중심선에 대해 수직인 계단 선분들 찾기
        for centerline in centerlines:
            centerline_dir = DxfModifier.get_line_direction(centerline)
            centerline_mid = DxfModifier.get_line_midpoint(centerline)

            # 수직 방향 계산 (중심선에 수직)
            perpendicular_dir = Vec2(-centerline_dir.y, centerline_dir.x)

            # 중심선 근처의 수직 선분들 찾기
            search_radius = 8000.0  # 8m 반경 (에스컬레이터 폭을 고려)
            perpendicular_lines = []

            for line in filtered_lines:
                if line == centerline:
                    continue

                line_mid = DxfModifier.get_line_midpoint(line)
                # 중심선 근처에 있는지 확인
                if line_mid.distance(centerline_mid) > search_radius:
                    continue

                line_dir = DxfModifier.get_line_direction(line)

                # 선분이 중심선에 수직인지 확인 (각도 차이가 약 90도)
                # 내적이 0에 가까우면 수직
                dot_product = abs(centerline_dir.x * line_dir.x + centerline_dir.y * line_dir.y)

                # 수직 조건: 내적의 절댓값이 0.2 이하 (약 78~102도 범위)
                if dot_product <= 0.2:
                    perpendicular_lines.append(line)

            # 수직 선분이 5개 이상이면 에스컬레이터로 판단
            if len(perpendicular_lines) >= 5:
                # 중심선과 수직 선분들을 하나의 그룹으로
                escalator_group = [centerline] + perpendicular_lines
                escalator_groups.append(escalator_group)
                print(f"중심선 에스컬레이터 발견: 중심선 1개 + 수직 계단 {len(perpendicular_lines)}개 = 총 {len(escalator_group)}개 선분")

        return escalator_groups

    @staticmethod
    def is_valid_x_pattern(group: List) -> bool:
        """그룹이 실제로 X자 패턴을 형성하는지 검증
        X자 패턴 조건:
        1. 정확히 2개의 대각선이 있어야 함
        2. 두 선분이 서로 교차해야 함
        3. 두 선분의 각도가 45~135도 범위에 있어야 함 (대각선)
        """
        # X자는 정확히 2개의 선분으로 이루어져야 함
        if len(group) != 2:
            return False

        line1, line2 = group[0], group[1]

        # 각 선분의 방향 벡터 계산
        dir1 = DxfModifier.get_line_direction(line1)
        dir2 = DxfModifier.get_line_direction(line2)

        # 방향 정규화
        len1 = math.sqrt(dir1.x**2 + dir1.y**2)
        len2 = math.sqrt(dir2.x**2 + dir2.y**2)

        if len1 == 0 or len2 == 0:
            return False

        dir1 = Vec2(dir1.x / len1, dir1.y / len1)
        dir2 = Vec2(dir2.x / len2, dir2.y / len2)

        # 두 벡터의 내적으로 각도 계산
        dot_product = dir1.x * dir2.x + dir1.y * dir2.y
        dot_product = max(-1.0, min(1.0, dot_product))
        angle_rad = math.acos(abs(dot_product))
        angle_deg = angle_rad * 180.0 / math.pi

        # 두 선분이 45~135도 사이의 각도를 이루어야 함 (대각선)
        if not (45.0 <= angle_deg <= 135.0):
            return False

        # 두 선분이 실제로 교차하는지 확인
        # 선분의 중점 간 거리가 가까워야 함 (같은 점에서 교차)
        mid1 = DxfModifier.get_line_midpoint(line1)
        mid2 = DxfModifier.get_line_midpoint(line2)
        distance = mid1.distance(mid2)

        # 중점 간 거리가 1000mm(1m) 이내여야 함
        if distance > 1000.0:
            return False

        return True

    @staticmethod
    def find_elevators_by_x_pattern(all_lines: List) -> List[Vec3]:
        """AA-LIN3 레이어의 X자 패턴으로 엘리베이터 찾기
        Returns: List of center points (Vec3)
        """
        elevator_positions = []

        # AA-LIN3 레이어의 선분들 찾기
        x_pattern_lines = [
            line for line in all_lines
            if line.dxf.layer.upper() == DxfModifier.ELEVATOR_X_LAYER_NAME.upper()
        ]

        print(f"'{DxfModifier.ELEVATOR_X_LAYER_NAME}' 레이어에 {len(x_pattern_lines)}개의 선분이 있습니다.")

        if not x_pattern_lines:
            return elevator_positions

        # AA-LIN3 레이어의 선분들을 그룹화 (가까운 선분들끼리)
        # X자를 이루는 선분들을 하나의 그룹으로 묶기
        search_radius = 2000.0  # 2m 반경
        x_groups = []
        used_lines = set()

        for line in x_pattern_lines:
            if line in used_lines:
                continue

            # 이 선분 근처의 다른 선분들 찾기
            line_mid = DxfModifier.get_line_midpoint(line)
            nearby_group = [line]
            used_lines.add(line)

            for other_line in x_pattern_lines:
                if other_line in used_lines:
                    continue
                other_mid = DxfModifier.get_line_midpoint(other_line)
                if line_mid.distance(other_mid) < search_radius:
                    nearby_group.append(other_line)
                    used_lines.add(other_line)

            if len(nearby_group) >= 2:  # 최소 2개 선분이 있어야 X 패턴 가능
                x_groups.append(nearby_group)

        print(f"{len(x_groups)}개의 X자 패턴 후보 그룹을 찾았습니다.")

        # 각 그룹에서 실제 X자 패턴인지 검증하고 엘리베이터 중심 찾기
        valid_count = 0
        for group in x_groups:
            # X자 패턴 검증
            if not DxfModifier.is_valid_x_pattern(group):
                print(f"  [X] X자 패턴 아님: {len(group)}개 선분이지만 모두 비슷한 방향")
                continue

            # 그룹의 중심점 계산
            center_x = sum(DxfModifier.get_line_midpoint(line).x for line in group) / len(group)
            center_y = sum(DxfModifier.get_line_midpoint(line).y for line in group) / len(group)
            center = Vec3(center_x, center_y, 0)

            elevator_positions.append(center)
            valid_count += 1
            print(f"  [O] 엘리베이터 발견: X자 중심=({center.x:.2f}, {center.y:.2f}), {len(group)}개 선분")

        print(f"총 {valid_count}개의 유효한 엘리베이터를 발견했습니다.")
        return elevator_positions

    @staticmethod
    def find_stairs_by_location(all_lines: List) -> List[List]:
        """특정 위치의 선분을 기준으로 평행한 선분들을 모두 찾아 계단으로 인식

        Args:
            all_lines: 모든 선분 리스트

        Returns:
            계단 그룹 리스트
        """
        stair_groups = []

        # 타겟 위치 (계단 시작 선분의 중점)
        target_location = Vec2(1401776.7704, 475575.1930)
        search_radius = 500.0  # 500mm 반경 내에서 기준 선분 찾기

        # 타겟 위치 근처의 선분 찾기
        reference_line = None
        min_distance = float('inf')

        for line in all_lines:
            line_mid = DxfModifier.get_line_midpoint(line)
            distance = Vec2(line_mid.x, line_mid.y).distance(target_location)

            if distance < min_distance and distance < search_radius:
                min_distance = distance
                reference_line = line

        if reference_line is None:
            print(f"타겟 위치 ({target_location.x:.2f}, {target_location.y:.2f}) 근처에서 기준 선분을 찾지 못했습니다.")
            return stair_groups

        ref_mid = DxfModifier.get_line_midpoint(reference_line)
        print(f"기준 선분 발견: 중점=({ref_mid.x:.2f}, {ref_mid.y:.2f}), 타겟과의 거리={min_distance:.2f}mm")

        # 기준 선분의 방향
        ref_direction = DxfModifier.get_line_direction(reference_line)
        tolerance_rad = DxfModifier.PARALLEL_ANGLE_TOLERANCE * math.pi / 180.0

        # 기준 선분과 평행한 모든 선분 찾기
        parallel_lines = [reference_line]
        parallel_search_radius = 20000.0  # 20m 반경 내에서 평행 선분 검색

        for line in all_lines:
            if line == reference_line:
                continue

            line_mid = DxfModifier.get_line_midpoint(line)

            # 기준 선분 근처에 있는지 확인
            if ref_mid.distance(line_mid) > parallel_search_radius:
                continue

            # 평행한지 확인
            line_direction = DxfModifier.get_line_direction(line)
            if DxfModifier.are_parallel(ref_direction, line_direction, tolerance_rad):
                parallel_lines.append(line)

        if len(parallel_lines) >= 5:  # 최소 5개 이상의 평행 선분
            stair_groups.append(parallel_lines)
            print(f"타겟 위치 기준 계단 발견: {len(parallel_lines)}개의 평행 선분")
        else:
            print(f"평행 선분이 충분하지 않음: {len(parallel_lines)}개 (최소 5개 필요)")

        return stair_groups

    @staticmethod
    def get_line_intersection(line1, line2) -> Vec2:
        """두 선분의 교차점 계산"""
        x1, y1 = line1.dxf.start.x, line1.dxf.start.y
        x2, y2 = line1.dxf.end.x, line1.dxf.end.y
        x3, y3 = line2.dxf.start.x, line2.dxf.start.y
        x4, y4 = line2.dxf.end.x, line2.dxf.end.y

        denom = (x1 - x2) * (y3 - y4) - (y1 - y2) * (x3 - x4)
        if abs(denom) < 1e-10:
            return None

        t = ((x1 - x3) * (y3 - y4) - (y1 - y3) * (x3 - x4)) / denom
        u = -((x1 - x2) * (y1 - y3) - (y1 - y2) * (x1 - x3)) / denom

        # 교차점이 두 선분 내부에 있는지 확인
        if 0 <= t <= 1 and 0 <= u <= 1:
            intersection_x = x1 + t * (x2 - x1)
            intersection_y = y1 + t * (y2 - y1)
            return Vec2(intersection_x, intersection_y)

        return None

    @staticmethod
    def find_open_side(center: Vec2, line1, line2, boundary_lines: List) -> tuple:
        """X자 중심 주변의 사각형을 찾고, AA-LIN1로 둘러싸이지 않은 변을 찾기
        Returns: (entrance_line_center, entrance_direction) or (None, None)
        """
        # X자 주변의 사각형 선분들 찾기 (AA-LIN3 또는 AA-LIN1)
        search_radius = 2000.0  # 2m 반경

        # X 중심 근처의 선분들 찾기
        nearby_lines = []
        for line in boundary_lines:
            line_mid = DxfModifier.get_line_midpoint(line)
            if line_mid.distance(center) < search_radius:
                nearby_lines.append(line)

        if not nearby_lines:
            return None, None

        # 사각형의 4변을 찾기 (수평/수직선)
        horizontal_lines = []
        vertical_lines = []

        for line in nearby_lines:
            dir_vec = DxfModifier.get_line_direction(line)
            # 수평선 확인 (y 변화가 거의 없음)
            if abs(dir_vec.y) < 0.1:  # 거의 수평
                horizontal_lines.append(line)
            # 수직선 확인 (x 변화가 거의 없음)
            elif abs(dir_vec.x) < 0.1:  # 거의 수직
                vertical_lines.append(line)

        # 사각형의 각 변에 대해 외부에 AA-LIN1 선분이 있는지 확인
        candidate_sides = horizontal_lines + vertical_lines

        if not candidate_sides:
            return None, None

        # 각 변에 대해 외부 경계선 체크
        side_scores = []
        for side in candidate_sides:
            side_mid = DxfModifier.get_line_midpoint(side)
            side_dir = DxfModifier.get_line_direction(side)

            # 변의 법선 벡터 (바깥쪽 방향)
            normal1 = Vec2(-side_dir.y, side_dir.x)
            normal2 = Vec2(side_dir.y, -side_dir.x)

            # 두 법선 방향 중 X 중심에서 먼 쪽 선택
            if side_mid.distance(Vec2(center.x + normal1.x * 100, center.y + normal1.y * 100)) > \
               side_mid.distance(Vec2(center.x + normal2.x * 100, center.y + normal2.y * 100)):
                normal = normal1
            else:
                normal = normal2

            # 이 변의 바깥쪽에 AA-LIN1 선분이 얼마나 있는지 확인
            check_distance = 1500.0  # 1.5m
            check_point = Vec2(side_mid.x + normal.x * check_distance,
                             side_mid.y + normal.y * check_distance)

            # 체크 포인트 근처의 경계선 개수 세기
            nearby_boundary_count = 0
            for boundary in boundary_lines:
                b_mid = DxfModifier.get_line_midpoint(boundary)
                if check_point.distance(b_mid) < 1000.0:  # 1m 이내
                    nearby_boundary_count += 1

            # 경계선이 적을수록 입구일 가능성이 높음
            side_scores.append((nearby_boundary_count, side, normal))

        # 경계선이 가장 적은 변을 입구로 선택
        side_scores.sort(key=lambda x: x[0])
        if side_scores:
            _, entrance_side, entrance_normal = side_scores[0]
            entrance_line_center = DxfModifier.get_line_midpoint(entrance_side)
            return entrance_line_center, entrance_normal

        return None, None

    @staticmethod
    def find_open_side_v2(center: Vec2, all_nearby_lines: List, boundary_lines: List) -> tuple:
        """X자 중심 주변의 사각형에서 AA-LIN1로 둘러싸이지 않은 변(입구)을 찾기
        Args:
            center: X자 패턴의 중심점
            all_nearby_lines: 중심 주변의 모든 선분들 (AA-LIN3 + AA-LIN1)
            boundary_lines: AA-LIN1 경계선들
        Returns: (entrance_line_center, entrance_direction) or (None, None)
        """
        if not all_nearby_lines:
            return None, None

        # 사각형의 4변을 찾기 (수평/수직선)
        horizontal_lines = []
        vertical_lines = []

        for line in all_nearby_lines:
            dir_vec = DxfModifier.get_line_direction(line)
            # 수평선 확인 (y 변화가 거의 없음)
            if abs(dir_vec.y) < 0.1:  # 거의 수평
                horizontal_lines.append(line)
            # 수직선 확인 (x 변화가 거의 없음)
            elif abs(dir_vec.x) < 0.1:  # 거의 수직
                vertical_lines.append(line)

        # 사각형의 각 변에 대해 외부에 AA-LIN1 선분이 있는지 확인
        candidate_sides = horizontal_lines + vertical_lines

        if not candidate_sides:
            return None, None

        # 각 변에 대해 외부 경계선 체크
        side_scores = []
        for side in candidate_sides:
            side_mid = DxfModifier.get_line_midpoint(side)
            side_dir = DxfModifier.get_line_direction(side)

            # 변의 법선 벡터 (바깥쪽 방향)
            normal1 = Vec2(-side_dir.y, side_dir.x)
            normal2 = Vec2(side_dir.y, -side_dir.x)

            # 두 법선 방향 중 X 중심에서 먼 쪽 선택 (바깥쪽 방향)
            test_point1 = Vec2(side_mid.x + normal1.x * 100, side_mid.y + normal1.y * 100)
            test_point2 = Vec2(side_mid.x + normal2.x * 100, side_mid.y + normal2.y * 100)

            if center.distance(test_point1) > center.distance(test_point2):
                normal = normal1
            else:
                normal = normal2

            # 이 변의 바깥쪽에 AA-LIN1 선분이 얼마나 있는지 확인
            check_distance = 1500.0  # 1.5m
            check_point = Vec2(side_mid.x + normal.x * check_distance,
                             side_mid.y + normal.y * check_distance)

            # 체크 포인트 근처의 경계선 개수 세기
            nearby_boundary_count = 0
            for boundary in boundary_lines:
                b_mid = DxfModifier.get_line_midpoint(boundary)
                if check_point.distance(b_mid) < 1000.0:  # 1m 이내
                    nearby_boundary_count += 1

            # 경계선이 적을수록 입구일 가능성이 높음
            side_scores.append((nearby_boundary_count, side, normal))

        # 경계선이 가장 적은 변을 입구로 선택
        side_scores.sort(key=lambda x: x[0])
        if side_scores:
            _, entrance_side, entrance_normal = side_scores[0]
            entrance_line_center = DxfModifier.get_line_midpoint(entrance_side)
            print(f"  입구 변 발견: 주변 경계선 {side_scores[0][0]}개, 변 중심=({entrance_line_center.x:.2f}, {entrance_line_center.y:.2f})")
            return entrance_line_center, entrance_normal

        return None, None


if __name__ == "__main__":
    DxfModifier.main()
