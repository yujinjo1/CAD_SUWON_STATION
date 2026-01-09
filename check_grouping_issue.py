import ezdxf
from ezdxf.math import Vec2, Vec3
import math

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
    angle_diff = math.degrees(math.acos(min(1.0, dot)))
    return dot > math.cos(math.radians(tol_deg)), angle_diff

def are_close(line1, line2, neighbor_distance):
    m1 = get_midpoint(line1)
    m2 = get_midpoint(line2)
    d = get_direction(line1)
    perp = Vec2(-d.y, d.x)
    diff = m2 - m1
    perp_dist = abs(diff.dot(perp))
    return perp_dist < neighbor_distance, perp_dist

# 파일 읽기
doc = ezdxf.readfile(r"C:\Users\yujinjo\cad\B1F _2_filtered_no_lin3.dxf")
msp = doc.modelspace()

# 모든 계단 레이어
stair_layers = ["AA-MKXS-PATT", "AA-PATT-LIN1", "AA-STXM-STRS"]
all_stair_lines = [
    e for e in msp
    if e.dxftype() == "LINE"
    and e.dxf.layer.upper() in [x.upper() for x in stair_layers]
]

# (58.58, 95.75) 근처 선분들
target_pos = Vec2(58.58, 95.75)
search_radius = 10.0

nearby_lines = []
for line in all_stair_lines:
    mid = get_midpoint(line)
    if mid.distance(target_pos) < search_radius:
        nearby_lines.append(line)

print(f"(58.58, 95.75) 근처 {search_radius} 반경 내: {len(nearby_lines)}개 선분\n")

# 현재 설정
SCALE = 0.003
NEIGHBOR_DISTANCE = 600.0 * SCALE  # 1.8

print(f"현재 NEIGHBOR_DISTANCE: {NEIGHBOR_DISTANCE:.3f}\n")

# 길이 3.3 선분 찾기
target_line_33 = None
for line in nearby_lines:
    if abs(get_length(line) - 3.3) < 0.1:
        target_line_33 = line
        break

if not target_line_33:
    print("길이 3.3 선분을 찾을 수 없습니다!")
else:
    print(f"길이 3.3 선분 발견:")
    mid_33 = get_midpoint(target_line_33)
    dir_33 = get_direction(target_line_33)
    print(f"  위치: ({mid_33.x:.2f}, {mid_33.y:.2f})")
    print(f"  방향: ({dir_33.x:.3f}, {dir_33.y:.3f})")
    print(f"  길이: {get_length(target_line_33):.3f}\n")

    # 다른 선분들과의 관계 체크
    print("다른 선분들과의 관계:")
    print(f"{'인덱스':>6} {'레이어':20} {'길이':>8} {'평행?':>8} {'각도차':>10} {'가까움?':>10} {'수직거리':>10}")
    print("-" * 90)

    compatible_count = 0
    for i, other_line in enumerate(nearby_lines):
        if other_line is target_line_33:
            continue

        length = get_length(other_line)
        layer = other_line.dxf.layer
        is_par, angle_diff = are_parallel(target_line_33, other_line)
        is_cls, perp_dist = are_close(target_line_33, other_line, NEIGHBOR_DISTANCE)

        compatible = is_par and is_cls
        if compatible:
            compatible_count += 1

        print(f"{i+1:6} {layer:20} {length:8.3f} {'Yes' if is_par else 'No':>8} {angle_diff:10.2f} {'Yes' if is_cls else 'No':>10} {perp_dist:10.3f}")

    print(f"\n호환 가능한 선분 수 (평행 AND 가까움): {compatible_count}개")
    print(f"길이 3.3 선분 포함 총: {compatible_count + 1}개")

    if compatible_count + 1 >= 6:
        print(f"-> MIN_LINES_IN_STAIR(6) 이상이므로 계단으로 인식되어야 합니다!")
    else:
        print(f"-> MIN_LINES_IN_STAIR(6) 미만이므로 계단으로 인식 안됨")
        print(f"\n문제:")
        print(f"  1. NEIGHBOR_DISTANCE({NEIGHBOR_DISTANCE:.3f})가 너무 작아서 일부 선분이 제외됨")
        print(f"  2. 또는 평행하지 않은 선분들이 섞여 있음")
