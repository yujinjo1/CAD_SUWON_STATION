import ezdxf
from ezdxf.math import Vec2
import math
from collections import deque
import os
from datetime import datetime

def get_direction(line):
    """선분의 방향 벡터 (정규화)"""
    start = Vec2(line.dxf.start.x, line.dxf.start.y)
    end = Vec2(line.dxf.end.x, line.dxf.end.y)
    diff = end - start
    length = diff.magnitude
    if length < 1e-10:
        return Vec2(1, 0)
    return diff / length

def are_parallel(line1, line2, tolerance_deg=5.0):
    """두 선분이 평행한가?"""
    dir1 = get_direction(line1)
    dir2 = get_direction(line2)
    dot = abs(dir1.dot(dir2))
    tolerance_rad = tolerance_deg * math.pi / 180.0
    return dot > math.cos(tolerance_rad)

def get_midpoint(line):
    """선분의 중점"""
    start = Vec2(line.dxf.start.x, line.dxf.start.y)
    end = Vec2(line.dxf.end.x, line.dxf.end.y)
    return (start + end) * 0.5

def are_close(line1, line2, max_distance=500.0):
    """두 선분이 가까운가? (중점 간 거리)"""
    mid1 = get_midpoint(line1)
    mid2 = get_midpoint(line2)
    distance = mid1.distance(mid2)
    return distance < max_distance

def split_large_group_spatially(group, max_size=30):
    """큰 그룹을 작은 클러스터로 분할"""
    if len(group) <= max_size:
        return [group]

    subgroups = []
    used = set()

    for i, line1 in enumerate(group):
        if i in used:
            continue

        # 새 서브그룹 시작
        subgroup = [line1]
        used.add(i)
        mid1 = get_midpoint(line1)

        # max_size까지만 같은 서브그룹에 추가
        for j, line2 in enumerate(group):
            if j in used or len(subgroup) >= max_size:
                continue

            mid2 = get_midpoint(line2)
            # 가까운 것만 같은 서브그룹
            if mid1.distance(mid2) < 1000.0:  # 1m 이내
                subgroup.append(line2)
                used.add(j)

        if len(subgroup) >= 10:
            subgroups.append(subgroup)

    return subgroups if subgroups else [group]

def find_parallel_groups_with_distance(lines, min_count=10, max_distance=500.0):
    """
    평행하고 가까운 선분들을 그룹화 (BFS 사용)
    - 평행해야 함
    - 일정 거리 안에 있어야 함
    - min_count개 이상이면 계단
    """
    groups = []
    visited = set()

    for i, start_line in enumerate(lines):
        if i in visited:
            continue

        # BFS로 이웃 탐색
        group = [start_line]
        visited.add(i)
        queue = deque([i])

        while queue:
            curr_idx = queue.popleft()
            curr_line = lines[curr_idx]

            # 이웃 찾기
            for j, other_line in enumerate(lines):
                if j in visited:
                    continue

                # 평행하고 + 가까우면 같은 그룹
                if are_parallel(curr_line, other_line) and are_close(curr_line, other_line, max_distance):
                    group.append(other_line)
                    visited.add(j)
                    queue.append(j)

        # 10개 이상이면 계단
        if len(group) >= min_count:
            # 큰 그룹은 분할
            if len(group) > 30:
                small_groups = split_large_group_spatially(group, max_size=30)
                groups.extend(small_groups)
            else:
                groups.append(group)

    return groups

def get_stair_start_point(group):
    """
    계단 그룹의 시작점 찾기
    선분들의 진행 방향에 수직인 방향으로 가장 앞쪽 지점
    """
    if not group:
        return (0, 0)

    # 대표 방향 벡터 (첫 번째 선분 기준)
    direction = get_direction(group[0])
    # 수직 방향 (계단이 진행되는 방향)
    perpendicular = Vec2(-direction.y, direction.x)

    # 모든 선분의 중점을 수직 방향으로 투영
    min_projection = float('inf')
    start_point = None

    for line in group:
        mid = get_midpoint(line)
        # 수직 방향으로 투영
        projection = mid.dot(perpendicular)

        if projection < min_projection:
            min_projection = projection
            start_point = mid

    if start_point:
        return (start_point.x, start_point.y)

    # 기본값: 그룹의 중심
    return get_group_center(group)

def get_group_center(group):
    """그룹의 중심점"""
    total_x = 0.0
    total_y = 0.0
    count = 0

    for line in group:
        total_x += line.dxf.start[0] + line.dxf.end[0]
        total_y += line.dxf.start[1] + line.dxf.end[1]
        count += 2

    return (total_x / count, total_y / count)

# === 메인 실행 ===
print("=== 계단 검출 시작 (거리 조건 추가) ===\n")

# DXF 파일 열기
input_file = r"C:\Users\yujinjo\cad\B1F _2.dxf"
doc = ezdxf.readfile(input_file)
msp = doc.modelspace()

# 3개 레이어에서 선분 가져오기
target_layers = ["AA-MKXS-PATT", "AA-PATT-LIN1", "AA-STXM-STRS"]
lines = []

print("레이어별 선분 수집:")
for entity in msp:
    if entity.dxftype() == 'LINE':
        if entity.dxf.layer.upper() in [l.upper() for l in target_layers]:
            lines.append(entity)

for layer_name in target_layers:
    count = sum(1 for line in lines if line.dxf.layer.upper() == layer_name.upper())
    print(f"  {layer_name}: {count}개")

print(f"\n총 선분 개수: {len(lines)}")

# 평행하고 가까운 선분 10개 이상인 그룹 찾기
MAX_DISTANCE = 200.0  # 200mm 이내에 있어야 같은 계단 (더 작게 분리)
stair_groups = find_parallel_groups_with_distance(lines, min_count=10, max_distance=MAX_DISTANCE)
print(f"\n최대 거리: {MAX_DISTANCE}mm")
print(f"발견된 계단: {len(stair_groups)}개\n")

# 각 그룹 정보
for i, group in enumerate(stair_groups):
    start_point = get_stair_start_point(group)
    print(f"계단 {i+1}: {len(group)}개 선분, 시작점({start_point[0]:.1f}, {start_point[1]:.1f})")

# ENTRANCE_MARKS 레이어 생성
if 'ENTRANCE_MARKS' not in doc.layers:
    doc.layers.add('ENTRANCE_MARKS')

# 기존 원 삭제
for entity in list(msp):
    if entity.dxftype() == 'CIRCLE' and entity.dxf.layer == 'ENTRANCE_MARKS':
        msp.delete_entity(entity)

# 계단 시작점에 원 그리기
for group in stair_groups:
    start_point = get_stair_start_point(group)
    msp.add_circle(
        center=(start_point[0], start_point[1], 0),
        radius=0.2,  # 0.2mm 반지름
        dxfattribs={'layer': 'ENTRANCE_MARKS', 'color': 1}
    )

# 저장
output_dir = r"C:\Users\yujinjo\cad\suwon_station_output"
os.makedirs(output_dir, exist_ok=True)
timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
output_file = os.path.join(output_dir, f"B1F_2_{timestamp}.dxf")
doc.saveas(output_file)

print(f"\n저장 완료: {output_file}")
print(f"{len(stair_groups)}개 계단 시작점에 빨간 원(반지름 0.2mm) 표시")
