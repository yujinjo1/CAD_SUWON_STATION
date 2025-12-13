import ezdxf
from ezdxf.math import Vec2, Vec3
import math
from collections import deque

def get_length(line):
    return Vec3(line.dxf.start).distance(Vec3(line.dxf.end))

def get_midpoint(line):
    s = Vec2(line.dxf.start.x, line.dxf.start.y)
    e = Vec2(line.dxf.end.x, line.dxf.end.y)
    return (s + e) * 0.5

def get_direction(line):
    s = Vec2(line.dxf.start.x, line.dxf.start.y)
    e = Vec2(line.dxf.end.x, line.dxf.end.y)
    diff = e - s
    return diff.normalize() if diff.magnitude > 1e-10 else Vec2(1, 0)

def are_parallel(line1, line2, tol_deg=5.0):
    d1 = get_direction(line1)
    d2 = get_direction(line2)
    dot = abs(d1.dot(d2))
    return dot > math.cos(math.radians(tol_deg)), math.degrees(math.acos(min(1.0, dot)))

def are_close(line1, line2, neighbor_distance):
    m1 = get_midpoint(line1)
    m2 = get_midpoint(line2)
    d = get_direction(line1)
    perp = Vec2(-d.y, d.x)
    diff = m2 - m1
    perp_dist = abs(diff.dot(perp))
    return perp_dist < neighbor_distance, perp_dist

# 파일 읽기
input_file = r"C:\Users\yujinjo\cad\FINAL\B2F_12.dxf"
doc = ezdxf.readfile(input_file)
msp = doc.modelspace()

stair_layers = ["AA-MKXS-PATT", "AA-PATT-LIN1", "AA-STXM-STRS"]

# 3.3m 길이 선분들 찾기
target_lines = []
for e in msp:
    if e.dxftype() != "LINE":
        continue
    if e.dxf.layer.upper() not in [x.upper() for x in stair_layers]:
        continue

    length = get_length(e)
    if abs(length - 3.3) < 0.2:
        target_lines.append(e)

print(f"B2F_12: 3.3m 길이 선분 {len(target_lines)}개\n")

if not target_lines:
    print("선분을 찾을 수 없습니다!")
    exit()

# 선분 상세 정보 (처음 10개만)
print("선분 상세 정보 (처음 10개):")
print(f"{'번호':>4} {'레이어':20} {'위치(x, y)':25} {'길이':>8} {'방향(x, y)':20}")
print("-" * 85)

for i, line in enumerate(target_lines[:10]):
    mid = get_midpoint(line)
    length = get_length(line)
    direction = get_direction(line)
    layer = line.dxf.layer
    print(f"{i+1:4} {layer:20} ({mid.x:8.2f}, {mid.y:8.2f}) {length:8.3f} ({direction.x:7.3f}, {direction.y:7.3f})")

# detector_final.py에서 계산된 NEIGHBOR_DISTANCE
SCALE = 0.000198  # 로그에서 확인된 값
NEIGHBOR_DISTANCE = 600.0 * SCALE

print(f"\ndetector_final.py 설정:")
print(f"  SCALE = {SCALE}")
print(f"  NEIGHBOR_DISTANCE = {NEIGHBOR_DISTANCE:.3f}")

# 평행성과 거리 체크 (처음 5개 선분만)
print(f"\n선분 간 관계 (처음 5개):")
print("(평행 여부 / 각도 차이 / 가까움 여부 / 수직 거리)")

for i in range(min(5, len(target_lines))):
    for j in range(i+1, min(5, len(target_lines))):
        is_par, angle_diff = are_parallel(target_lines[i], target_lines[j])
        is_cls, perp_dist = are_close(target_lines[i], target_lines[j], NEIGHBOR_DISTANCE)

        par_str = "Y" if is_par else "N"
        cls_str = "Y" if is_cls else "N"

        print(f"[{i+1:2}] <-> [{j+1:2}]: {par_str}/{angle_diff:5.1f}deg / {cls_str}/{perp_dist:6.3f}")

# 더 큰 NEIGHBOR_DISTANCE로 테스트
test_distances = [0.2, 0.5, 1.0, 1.8]

print(f"\n다양한 NEIGHBOR_DISTANCE 테스트:")

for test_dist in test_distances:
    compatible_count = 0

    for i in range(min(5, len(target_lines))):
        for j in range(i+1, min(5, len(target_lines))):
            is_par, _ = are_parallel(target_lines[i], target_lines[j])
            is_cls, _ = are_close(target_lines[i], target_lines[j], test_dist)
            if is_par and is_cls:
                compatible_count += 1

    print(f"  NEIGHBOR_DISTANCE = {test_dist}: 호환 쌍 {compatible_count}개")

# 전체 그룹화 (NEIGHBOR_DISTANCE = 1.8로)
NEIGHBOR_DISTANCE = 1.8

compatible_matrix = [[False for _ in range(len(target_lines))] for _ in range(len(target_lines))]

for i in range(len(target_lines)):
    for j in range(i+1, len(target_lines)):
        is_par, _ = are_parallel(target_lines[i], target_lines[j])
        is_cls, _ = are_close(target_lines[i], target_lines[j], NEIGHBOR_DISTANCE)
        compatible = is_par and is_cls
        compatible_matrix[i][j] = compatible
        compatible_matrix[j][i] = compatible

# BFS 그룹화
visited = [False] * len(target_lines)
groups = []

for i in range(len(target_lines)):
    if visited[i]:
        continue

    group = [i]
    visited[i] = True
    queue = deque([i])

    while queue:
        curr = queue.popleft()
        for j in range(len(target_lines)):
            if visited[j]:
                continue
            if compatible_matrix[curr][j]:
                visited[j] = True
                group.append(j)
                queue.append(j)

    groups.append(group)

print(f"\nNEIGHBOR_DISTANCE = 1.8로 그룹화:")
print(f"총 {len(groups)}개 그룹")
for i, group in enumerate(groups):
    print(f"  그룹 {i+1}: {len(group)}개 선분")
    if len(group) >= 6:
        print(f"    -> [O] MIN_LINES_IN_STAIR(6) 이상, 계단으로 인식되어야 함!")
    else:
        print(f"    -> [X] MIN_LINES_IN_STAIR(6) 미만")
