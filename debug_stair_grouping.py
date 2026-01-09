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
    return abs(d1.dot(d2)) > math.cos(math.radians(tol_deg))

def are_close(line1, line2, neighbor_distance):
    m1 = get_midpoint(line1)
    m2 = get_midpoint(line2)
    d = get_direction(line1)
    perp = Vec2(-d.y, d.x)
    diff = m2 - m1
    return abs(diff.dot(perp)) < neighbor_distance

# 파일 읽기
doc = ezdxf.readfile(r"C:\Users\yujinjo\cad\B1F _2_filtered_no_lin3.dxf")
msp = doc.modelspace()

# AA-STXM-STRS 레이어의 선분만 가져오기
stxm_lines = [
    e for e in msp
    if e.dxftype() == "LINE" and e.dxf.layer.upper() == "AA-STXM-STRS"
]

print(f"AA-STXM-STRS 레이어 선분 개수: {len(stxm_lines)}개\n")

# 3.3과 3.7 길이의 선분들만 추출
target_lines_33 = []
target_lines_37 = []

for line in stxm_lines:
    length = get_length(line)
    if abs(length - 3.3) < 0.2:
        target_lines_33.append(line)
    elif abs(length - 3.7) < 0.2:
        target_lines_37.append(line)

print(f"길이 3.3 근처: {len(target_lines_33)}개")
print(f"길이 3.7 근처: {len(target_lines_37)}개\n")

# 현재 설정값
SCALE = 0.003
NEIGHBOR_DISTANCE = 600.0 * SCALE  # 1.768

print(f"현재 NEIGHBOR_DISTANCE: {NEIGHBOR_DISTANCE:.3f}\n")

# 각 길이별로 그룹화 테스트
for target_length, target_lines in [(3.3, target_lines_33), (3.7, target_lines_37)]:
    print(f"{'='*60}")
    print(f"길이 {target_length} 선분 그룹화 테스트")
    print(f"{'='*60}")

    if not target_lines:
        print("선분 없음\n")
        continue

    # BFS 그룹화
    groups = []
    visited = set()

    for i, base in enumerate(target_lines):
        if i in visited:
            continue

        group = [base]
        visited.add(i)
        q = deque([i])

        while q:
            idx = q.popleft()
            cur = target_lines[idx]

            for j, other in enumerate(target_lines):
                if j in visited:
                    continue

                is_parallel = are_parallel(cur, other)
                is_close = are_close(cur, other, NEIGHBOR_DISTANCE)

                if is_parallel and is_close:
                    visited.add(j)
                    group.append(other)
                    q.append(j)

        groups.append(group)

    print(f"총 {len(groups)}개 그룹 발견\n")

    for i, group in enumerate(groups):
        print(f"그룹 {i+1}: {len(group)}개 선분")

        # 그룹의 중심 위치
        all_mids = [get_midpoint(line) for line in group]
        center_x = sum(m.x for m in all_mids) / len(all_mids)
        center_y = sum(m.y for m in all_mids) / len(all_mids)
        print(f"  중심 위치: ({center_x:.2f}, {center_y:.2f})")

        # MIN_LINES_IN_STAIR = 6 기준 체크
        if len(group) >= 6:
            print(f"  [O] 계단으로 인식됨 (>= 6개)")
        else:
            print(f"  [X] 계단으로 인식 안됨 (< 6개)")
            print(f"  -> 이 그룹이 검출되려면 MIN_LINES_IN_STAIR를 {len(group)} 이하로 줄여야 함")

        print()

print("\n" + "="*60)
print("권장 사항:")
print("="*60)
print("1. 더 작은 계단도 인식하려면 MIN_LINES_IN_STAIR를 더 줄이세요")
print("2. 또는 NEIGHBOR_DISTANCE를 조정하여 더 먼 선분도 같은 그룹으로 묶으세요")
print("3. 특정 길이(3.3, 3.7)의 선분을 별도로 처리하는 로직 추가")
