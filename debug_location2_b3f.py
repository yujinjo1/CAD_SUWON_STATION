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
input_file = r"C:\Users\yujinjo\cad\B3F_stairs_only.dxf"
doc = ezdxf.readfile(input_file)
msp = doc.modelspace()

# 계단 레이어
stair_layers = ["AA-MKXS-PATT", "AA-PATT-LIN1", "AA-STXM-STRS"]

# (230.8461, 115.3038) 근처의 3.3 길이 선분들
target_pos = Vec2(230.8461, 115.3038)
search_radius = 5.0

target_lines = []
for e in msp:
    if e.dxftype() != "LINE":
        continue
    if e.dxf.layer.upper() not in [x.upper() for x in stair_layers]:
        continue

    mid = get_midpoint(e)
    length = get_length(e)

    if mid.distance(target_pos) < search_radius and abs(length - 3.3) < 0.2:
        target_lines.append(e)

print(f"(230.85, 115.30) 근처 길이 3.3 선분: {len(target_lines)}개\n")

if not target_lines:
    print("선분을 찾을 수 없습니다!")
    exit()

# 선분들의 상세 정보
print("선분 상세 정보:")
print(f"{'번호':>4} {'레이어':20} {'위치(x, y)':25} {'길이':>8} {'방향(x, y)':20}")
print("-" * 85)

for i, line in enumerate(target_lines):
    mid = get_midpoint(line)
    length = get_length(line)
    direction = get_direction(line)
    layer = line.dxf.layer
    print(f"{i+1:4} {layer:20} ({mid.x:8.2f}, {mid.y:8.2f}) {length:8.3f} ({direction.x:7.3f}, {direction.y:7.3f})")

# 현재 설정
SCALE = 0.003
NEIGHBOR_DISTANCE = 600.0 * SCALE  # 1.8

print(f"\n현재 NEIGHBOR_DISTANCE: {NEIGHBOR_DISTANCE:.3f}")

# 평행성과 거리 체크
print(f"\n선분 간 관계 (처음 5개만):")
print("(평행 여부 / 각도 차이 / 가까움 여부 / 수직 거리)")
print()

compatible_matrix = [[False for _ in range(len(target_lines))] for _ in range(len(target_lines))]

for i in range(min(5, len(target_lines))):
    for j in range(i+1, min(5, len(target_lines))):
        is_par, angle_diff = are_parallel(target_lines[i], target_lines[j])
        is_cls, perp_dist = are_close(target_lines[i], target_lines[j], NEIGHBOR_DISTANCE)

        compatible = is_par and is_cls
        compatible_matrix[i][j] = compatible
        compatible_matrix[j][i] = compatible

        par_str = "Y" if is_par else "N"
        cls_str = "Y" if is_cls else "N"

        print(f"[{i+1:2}] <-> [{j+1:2}]: {par_str}/{angle_diff:5.1f}deg / {cls_str}/{perp_dist:6.3f}")

# 전체 호환성 계산
for i in range(len(target_lines)):
    for j in range(i+1, len(target_lines)):
        is_par, _ = are_parallel(target_lines[i], target_lines[j])
        is_cls, _ = are_close(target_lines[i], target_lines[j], NEIGHBOR_DISTANCE)
        compatible = is_par and is_cls
        compatible_matrix[i][j] = compatible
        compatible_matrix[j][i] = compatible

# BFS 그룹화
print(f"\nBFS 그룹화:")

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

print(f"총 {len(groups)}개 그룹")
for i, group in enumerate(groups):
    print(f"  그룹 {i+1}: {len(group)}개 선분 - 인덱스: {[x+1 for x in group]}")

    if len(group) >= 6:
        print(f"    -> [O] MIN_LINES_IN_STAIR(6) 이상, 계단으로 인식되어야 함!")
    else:
        print(f"    -> [X] MIN_LINES_IN_STAIR(6) 미만, 계단으로 인식 안됨")

print(f"\n문제 진단:")
if len(groups) == 1 and len(groups[0]) >= 6:
    print("  모든 선분이 하나로 그룹화되었고 6개 이상입니다.")
    print("  이 계단은 검출되어야 하는데 검출되지 않았습니다.")
    print("  -> detector_final.py의 다른 부분에서 필터링되었을 가능성이 있습니다.")
elif any(len(g) >= 6 for g in groups):
    print("  일부 그룹이 6개 이상입니다.")
    print("  -> 이 그룹들은 검출되어야 합니다.")
else:
    print("  선분들이 여러 그룹으로 나뉘어져 있거나 각 그룹이 6개 미만입니다.")
    print(f"  -> NEIGHBOR_DISTANCE({NEIGHBOR_DISTANCE:.3f})가 너무 작거나")
    print(f"  -> 평행 허용 각도(5도)가 너무 작을 수 있습니다.")
