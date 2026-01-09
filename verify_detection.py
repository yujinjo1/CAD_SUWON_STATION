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

print(f"검출된 계단 마크: {len(stair_marks)}개\n")

# (58.58, 95.75) 근처에 마크가 있는지 확인
target_pos = Vec2(58.58, 95.75)
search_radius = 10.0

nearby_marks = []
for mark in stair_marks:
    mark_pos = Vec2(mark.dxf.location.x, mark.dxf.location.y)
    dist = mark_pos.distance(target_pos)
    if dist < search_radius:
        nearby_marks.append((mark, mark_pos, dist))

print(f"(58.58, 95.75) 근처 {search_radius} 반경 내 계단 마크:")
if nearby_marks:
    for i, (mark, pos, dist) in enumerate(sorted(nearby_marks, key=lambda x: x[2])):
        print(f"  [{i+1}] 위치: ({pos.x:.2f}, {pos.y:.2f}), 거리: {dist:.2f}")
    print(f"\n[O] 이 위치의 계단이 검출되었습니다!")
else:
    print(f"  없음")
    print(f"\n[X] 이 위치의 계단이 검출되지 않았습니다.")

# 모든 마크 위치 출력 (처음 10개)
print(f"\n전체 계단 마크 (처음 10개):")
for i, mark in enumerate(stair_marks[:10]):
    pos = Vec2(mark.dxf.location.x, mark.dxf.location.y)
    print(f"  [{i+1}] ({pos.x:.2f}, {pos.y:.2f})")
