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

# 파일 읽기
doc = ezdxf.readfile(r"C:\Users\yujinjo\cad\B1F _2_filtered_no_lin3.dxf")
msp = doc.modelspace()

# AA-STXM-STRS 레이어의 선분만 가져오기
stxm_lines = [
    e for e in msp
    if e.dxftype() == "LINE" and e.dxf.layer.upper() == "AA-STXM-STRS"
]

print(f"AA-STXM-STRS 레이어 선분 개수: {len(stxm_lines)}개\n")

# 길이별로 분류
length_groups = {}
for line in stxm_lines:
    length = get_length(line)
    length_rounded = round(length, 1)
    if length_rounded not in length_groups:
        length_groups[length_rounded] = []
    length_groups[length_rounded].append(line)

print("=== 길이별 선분 개수 ===")
for length in sorted(length_groups.keys()):
    count = len(length_groups[length])
    print(f"길이 {length}: {count}개")

# 3.3과 3.7 길이의 선분들 상세 분석
for target_length in [3.3, 3.7]:
    print(f"\n=== 길이 {target_length} 선분 분석 ===")

    # 해당 길이 근처의 선분들 찾기 (±0.2 허용)
    target_lines = []
    for line in stxm_lines:
        length = get_length(line)
        if abs(length - target_length) < 0.2:
            target_lines.append(line)

    if not target_lines:
        print(f"길이 {target_length} 근처의 선분이 없습니다.")
        continue

    print(f"총 {len(target_lines)}개 발견")

    # 처음 5개의 선분 정보 출력
    print("\n처음 5개 선분:")
    for i, line in enumerate(target_lines[:5]):
        mid = get_midpoint(line)
        length = get_length(line)
        direction = get_direction(line)
        angle = math.degrees(math.atan2(direction.y, direction.x))
        print(f"  [{i+1}] 중점: ({mid.x:.2f}, {mid.y:.2f}), 길이: {length:.3f}, 각도: {angle:.1f}°")

    # 인접한 선분들 간의 거리 확인 (평행한 선분들 사이의 간격)
    if len(target_lines) >= 2:
        print("\n인접 선분 간 수직 거리:")

        # 첫 번째 선분의 방향
        base_dir = get_direction(target_lines[0])
        perp_dir = Vec2(-base_dir.y, base_dir.x)  # 수직 방향

        distances = []
        for i in range(min(10, len(target_lines) - 1)):
            mid1 = get_midpoint(target_lines[i])
            mid2 = get_midpoint(target_lines[i + 1])

            # 수직 방향 거리
            diff = mid2 - mid1
            perp_dist = abs(diff.dot(perp_dir))
            distances.append(perp_dist)

            print(f"  선분 {i+1} <-> {i+2}: {perp_dist:.3f}")

        if distances:
            print(f"\n평균 수직 거리: {sum(distances) / len(distances):.3f}")
            print(f"최소 수직 거리: {min(distances):.3f}")
            print(f"최대 수직 거리: {max(distances):.3f}")

print("\n" + "="*60)
print(f"현재 NEIGHBOR_DISTANCE 설정: 600.0 * SCALE")
print(f"현재 SCALE: 0.003 (예상)")
print(f"현재 NEIGHBOR_DISTANCE: 1.768 (예상)")
print("="*60)
