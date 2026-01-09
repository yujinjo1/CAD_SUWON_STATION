import ezdxf
from ezdxf.math import Vec2, Vec3

# 출력 파일 읽기
output_file = r"C:\Users\yujinjo\cad\OUTPUT\auto_detect_final_B1F _2_filtered_no_lin3_20251212_133227.dxf"

doc = ezdxf.readfile(output_file)
msp = doc.modelspace()

# ENTRANCE_MARKS 레이어의 모든 포인트 가져오기
stair_marks = [
    e for e in msp
    if e.dxftype() == "POINT" and e.dxf.layer == "ENTRANCE_MARKS"
]

print(f"총 계단 마크: {len(stair_marks)}개\n")

# 사용자가 제공한 두 위치
target_locations = [
    (258.1963, 109.4576, "첫 번째 위치 (3.3 길이)"),
    (114.1574, 106.8538, "두 번째 위치 (3.7 길이)")
]

search_radius = 5.0  # 5 단위 반경

for tx, ty, desc in target_locations:
    print(f"{'='*60}")
    print(f"{desc}: ({tx:.2f}, {ty:.2f})")
    print(f"{'='*60}")

    target_pos = Vec2(tx, ty)

    # 근처 마크 찾기
    nearby_marks = []
    for mark in stair_marks:
        mark_pos = Vec2(mark.dxf.location.x, mark.dxf.location.y)
        dist = mark_pos.distance(target_pos)
        if dist < search_radius:
            nearby_marks.append((mark, mark_pos, dist))

    if nearby_marks:
        print(f"{search_radius} 반경 내 계단 마크: {len(nearby_marks)}개")
        for i, (mark, pos, dist) in enumerate(sorted(nearby_marks, key=lambda x: x[2])):
            print(f"  [{i+1}] 위치: ({pos.x:.2f}, {pos.y:.2f}), 거리: {dist:.2f}")
        print(f"\n[O] 이 위치의 계단이 검출되었습니다!")
    else:
        print(f"{search_radius} 반경 내 계단 마크: 없음")
        print(f"\n[X] 이 위치의 계단이 검출되지 않았습니다!")

        # 가장 가까운 마크 찾기
        if stair_marks:
            closest_mark = None
            closest_dist = float('inf')
            for mark in stair_marks:
                mark_pos = Vec2(mark.dxf.location.x, mark.dxf.location.y)
                dist = mark_pos.distance(target_pos)
                if dist < closest_dist:
                    closest_dist = dist
                    closest_mark = (mark, mark_pos)

            if closest_mark:
                _, pos = closest_mark
                print(f"\n가장 가까운 계단 마크:")
                print(f"  위치: ({pos.x:.2f}, {pos.y:.2f}), 거리: {closest_dist:.2f}")

    print()

# 원본 파일에서 해당 위치의 선분들 분석
print(f"\n{'='*60}")
print("원본 파일 분석")
print(f"{'='*60}\n")

input_file = r"C:\Users\yujinjo\cad\B1F _2_filtered_no_lin3.dxf"
doc_input = ezdxf.readfile(input_file)
msp_input = doc_input.modelspace()

stair_layers = ["AA-MKXS-PATT", "AA-PATT-LIN1", "AA-STXM-STRS"]

for tx, ty, desc in target_locations:
    print(f"{desc}: ({tx:.2f}, {ty:.2f})")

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

    # 길이별 분류
    length_groups = {}
    for line, mid, length in nearby_lines:
        length_rounded = round(length, 1)
        if length_rounded not in length_groups:
            length_groups[length_rounded] = 0
        length_groups[length_rounded] += 1

    for length in sorted(length_groups.keys()):
        print(f"    길이 {length}: {length_groups[length]}개")

    print()
