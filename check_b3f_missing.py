import ezdxf
from ezdxf.math import Vec2, Vec3

# 출력 파일 확인
output_file = r"C:\Users\yujinjo\cad\OUTPUT\auto_detect_final_B3F_stairs_only_20251212_141221.dxf"
input_file = r"C:\Users\yujinjo\cad\B3F_stairs_only.dxf"

# 출력 파일 읽기
doc = ezdxf.readfile(output_file)
msp = doc.modelspace()

# ENTRANCE_MARKS 레이어의 모든 포인트
stair_marks = [
    e for e in msp
    if e.dxftype() == "POINT" and e.dxf.layer == "ENTRANCE_MARKS"
]

print(f"B3F 총 계단 마크: {len(stair_marks)}개\n")

# 누락된 위치들
missing_locations = [
    (210.1062, 96.2038, "위치 1"),
    (230.8461, 115.3038, "위치 2"),
    (131.7600, 110.5538, "위치 3")
]

search_radius = 5.0

for tx, ty, desc in missing_locations:
    print(f"{'='*60}")
    print(f"{desc}: ({tx:.4f}, {ty:.4f})")
    print(f"{'='*60}")

    target_pos = Vec2(tx, ty)

    # 출력 파일에서 근처 마크 찾기
    nearby_marks = []
    for mark in stair_marks:
        mark_pos = Vec2(mark.dxf.location.x, mark.dxf.location.y)
        dist = mark_pos.distance(target_pos)
        if dist < search_radius:
            nearby_marks.append((mark, mark_pos, dist))

    if nearby_marks:
        print(f"[O] 검출됨 - {search_radius} 반경 내 마크: {len(nearby_marks)}개")
        for i, (mark, pos, dist) in enumerate(sorted(nearby_marks, key=lambda x: x[2])):
            print(f"  [{i+1}] ({pos.x:.2f}, {pos.y:.2f}), 거리: {dist:.2f}")
    else:
        print(f"[X] 검출 안됨 - {search_radius} 반경 내 마크 없음")

    print()

# 원본 파일에서 해당 위치의 선분 분석
print(f"\n{'='*60}")
print("원본 B3F 파일 분석")
print(f"{'='*60}\n")

doc_input = ezdxf.readfile(input_file)
msp_input = doc_input.modelspace()

stair_layers = ["AA-MKXS-PATT", "AA-PATT-LIN1", "AA-STXM-STRS"]

for tx, ty, desc in missing_locations:
    print(f"{desc}: ({tx:.4f}, {ty:.4f})")

    target_pos = Vec2(tx, ty)
    search_radius = 5.0

    nearby_lines = []
    for e in msp_input:
        if e.dxftype() != "LINE":
            continue
        if e.dxf.layer.upper() not in [x.upper() for x in stair_layers]:
            continue

        # 선분의 중점
        s = Vec2(e.dxf.start.x, e.dxf.start.y)
        en = Vec2(e.dxf.end.x, e.dxf.end.y)
        mid = (s + en) * 0.5

        if mid.distance(target_pos) < search_radius:
            length = Vec3(e.dxf.start).distance(Vec3(e.dxf.end))
            nearby_lines.append((e, mid, length))

    print(f"  {search_radius} 반경 내 선분: {len(nearby_lines)}개")

    if nearby_lines:
        # 길이별 분류
        length_groups = {}
        for line, mid, length in nearby_lines:
            length_rounded = round(length, 1)
            if length_rounded not in length_groups:
                length_groups[length_rounded] = []
            length_groups[length_rounded].append((line, mid))

        for length in sorted(length_groups.keys()):
            print(f"    길이 {length}: {len(length_groups[length])}개")

        # 가장 많은 길이 그룹
        if length_groups:
            max_length = max(length_groups.keys(), key=lambda k: len(length_groups[k]))
            max_count = len(length_groups[max_length])
            print(f"  -> 주요 길이: {max_length}m ({max_count}개 선분)")
            if max_count >= 6:
                print(f"  -> [O] 6개 이상, 계단으로 인식되어야 함!")
            else:
                print(f"  -> [X] 6개 미만, MIN_LINES_IN_STAIR 미달")

    print()
