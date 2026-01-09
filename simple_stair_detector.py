import ezdxf
from ezdxf.math import Vec2
import math
from collections import deque
import os
from datetime import datetime

def get_line_direction(line):
    """선분의 방향 벡터 (정규화)"""
    start = Vec2(line.dxf.start.x, line.dxf.start.y)
    end = Vec2(line.dxf.end.x, line.dxf.end.y)
    direction = end - start
    length = direction.magnitude
    if length < 1e-10:
        return Vec2(1, 0)
    return direction / length

def get_line_midpoint(line):
    """선분의 중점"""
    start = Vec2(line.dxf.start.x, line.dxf.start.y)
    end = Vec2(line.dxf.end.x, line.dxf.end.y)
    return (start + end) * 0.5

def are_parallel(dir1, dir2, tolerance_degrees=5.0):
    """두 방향 벡터가 평행한지 확인"""
    tolerance_rad = tolerance_degrees * math.pi / 180.0
    dot = abs(dir1.dot(dir2))
    return dot > math.cos(tolerance_rad)

def split_large_group(group, max_size=20):
    """
    큰 그룹을 공간적으로 작은 그룹들로 분할
    """
    if len(group) <= max_size:
        return [group]

    # 그룹의 중점들을 기준으로 클러스터링
    MAX_CLUSTER_DIST = 1000.0  # 1m 이내면 같은 계단

    clusters = []
    used = set()

    for i, line1 in enumerate(group):
        if i in used:
            continue

        cluster = [line1]
        used.add(i)
        mid1 = get_line_midpoint(line1)

        for j, line2 in enumerate(group):
            if j in used or len(cluster) >= max_size:
                continue

            mid2 = get_line_midpoint(line2)
            if mid1.distance(mid2) < MAX_CLUSTER_DIST:
                cluster.append(line2)
                used.add(j)

        if len(cluster) >= 3:
            clusters.append(cluster)

    return clusters

def find_stair_groups(lines):
    """
    평행한 선분들을 그룹화하여 계단 찾기
    간단한 알고리즘: 평행하고 가까운 선분들을 연결
    """
    MIN_LINES = 3  # 최소 3개 선분
    MAX_DISTANCE = 150.0  # 최대 거리 (mm) - 더 작게 분할
    MAX_GROUP_SIZE = 20  # 한 계단 최대 선분 개수

    groups = []
    visited = set()

    for i, line1 in enumerate(lines):
        if i in visited:
            continue

        # 새로운 그룹 시작
        group = [line1]
        visited.add(i)
        queue = deque([i])

        while queue:
            curr_idx = queue.popleft()
            curr_line = lines[curr_idx]
            curr_dir = get_line_direction(curr_line)
            curr_mid = get_line_midpoint(curr_line)

            # 이웃 찾기
            for j, line2 in enumerate(lines):
                if j in visited:
                    continue

                dir2 = get_line_direction(line2)
                mid2 = get_line_midpoint(line2)

                # 평행하고 가까운지 확인
                if are_parallel(curr_dir, dir2):
                    distance = curr_mid.distance(mid2)
                    if distance < MAX_DISTANCE:
                        group.append(line2)
                        visited.add(j)
                        queue.append(j)

        # 최소 개수 이상이면 계단으로 인정
        if len(group) >= MIN_LINES:
            # 큰 그룹은 분할
            if len(group) > MAX_GROUP_SIZE:
                small_groups = split_large_group(group, MAX_GROUP_SIZE)
                groups.extend(small_groups)
            else:
                groups.append(group)

    return groups

def calculate_group_center(group):
    """그룹의 중심점 계산"""
    total_x = 0.0
    total_y = 0.0
    count = 0

    for line in group:
        total_x += line.dxf.start[0] + line.dxf.end[0]
        total_y += line.dxf.start[1] + line.dxf.end[1]
        count += 2

    return (total_x / count, total_y / count)

# === 메인 실행 ===
print("=== 간단한 계단 검출 알고리즘 ===\n")

# DXF 파일 열기
input_file = r"C:\Users\yujinjo\cad\B1F _2.dxf"
doc = ezdxf.readfile(input_file)
msp = doc.modelspace()

# 3개 레이어에서 선분 수집
target_layers = ["AA-MKXS-PATT", "AA-PATT-LIN1", "AA-STXM-STRS"]
target_lines = []

for entity in msp:
    if entity.dxftype() == 'LINE':
        if entity.dxf.layer.upper() in [l.upper() for l in target_layers]:
            # 너무 긴 선분 제외 (5m 이상)
            start = entity.dxf.start
            end = entity.dxf.end
            length = ((end[0]-start[0])**2 + (end[1]-start[1])**2)**0.5
            if length < 5000.0:
                target_lines.append(entity)

print(f"검색 대상 선분: {len(target_lines)}개\n")

# 계단 그룹 찾기
stair_groups = find_stair_groups(target_lines)
print(f"발견된 계단 그룹: {len(stair_groups)}개\n")

# 각 그룹 정보 출력
for i, group in enumerate(stair_groups):
    center = calculate_group_center(group)
    print(f"그룹 {i+1}: {len(group)}개 선분, 중심 ({center[0]:.1f}, {center[1]:.1f})")

# ENTRANCE_MARKS 레이어에 원 그리기
if 'ENTRANCE_MARKS' not in doc.layers:
    doc.layers.add('ENTRANCE_MARKS')

# 기존 ENTRANCE_MARKS 레이어의 원 삭제
for entity in list(msp):
    if entity.dxftype() == 'CIRCLE' and entity.dxf.layer == 'ENTRANCE_MARKS':
        msp.delete_entity(entity)

# 새로운 원 추가
CIRCLE_RADIUS = 150.0  # 150mm 반지름
for group in stair_groups:
    center = calculate_group_center(group)
    msp.add_circle(
        center=(center[0], center[1], 0),
        radius=CIRCLE_RADIUS,
        dxfattribs={'layer': 'ENTRANCE_MARKS', 'color': 1}  # 빨간색
    )

# 파일 저장
output_dir = r"C:\Users\yujinjo\cad\suwon_station_output"
os.makedirs(output_dir, exist_ok=True)
timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
output_file = os.path.join(output_dir, f"B1F_2_simple_{timestamp}.dxf")
doc.saveas(output_file)

print(f"\n결과 저장: {output_file}")
print(f"{len(stair_groups)}개 계단에 빨간 원(반지름 {CIRCLE_RADIUS}mm) 표시")
