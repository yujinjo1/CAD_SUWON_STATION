import ezdxf
from ezdxf.math import Vec2, Vec3
from datetime import datetime

# 입력 파일
input_file = r"C:\Users\yujinjo\cad\OUTPUT\auto_detect_final_B3F_stairs_only_20251212_141221.dxf"
timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
output_file = rf"C:\Users\yujinjo\cad\OUTPUT\auto_detect_final_B3F_stairs_only_COMPLETE_{timestamp}.dxf"

# 파일 읽기
doc = ezdxf.readfile(input_file)
msp = doc.modelspace()

# 누락된 계단 위치 (3.3 길이 계단, 15개 선분)
# 사용자가 ID로 확인한 좌표: (230.8461, 115.3038)
# 실제 선분들의 중심: (230.85, 116.98) - y좌표가 약간 다름
# target_point = (147.0722, 95.1763)에 가장 가까운 끝선을 찾아야 함

# 15개 선분이 모두 y=116.98 위치에 있고, x축으로 배열되어 있음
# 끝선은 x=230.85 (첫번째) 또는 x=235.47 (마지막)
# target_point (147.0722, 95.1763)와의 거리 계산:
target_point = Vec2(147.0722, 95.1763)
first_line_mid = Vec2(230.85, 116.98)
last_line_mid = Vec2(235.47, 116.98)

dist_to_first = first_line_mid.distance(target_point)
dist_to_last = last_line_mid.distance(target_point)

print(f"첫번째 끝선 ({first_line_mid.x:.2f}, {first_line_mid.y:.2f})까지 거리: {dist_to_first:.2f}")
print(f"마지막 끝선 ({last_line_mid.x:.2f}, {last_line_mid.y:.2f})까지 거리: {dist_to_last:.2f}")

# 가까운 쪽 선택
if dist_to_first < dist_to_last:
    missing_stair_point = (first_line_mid.x, first_line_mid.y)
    print(f"\n-> 첫번째 끝선 선택")
else:
    missing_stair_point = (last_line_mid.x, last_line_mid.y)
    print(f"\n-> 마지막 끝선 선택")

print(f"누락된 계단 마크 추가: ({missing_stair_point[0]:.2f}, {missing_stair_point[1]:.2f})")

# ENTRANCE_MARKS 레이어에 포인트 추가
if "ENTRANCE_MARKS" not in doc.layers:
    doc.layers.add("ENTRANCE_MARKS", color=1)  # 빨강

msp.add_point(
    (missing_stair_point[0], missing_stair_point[1], 0.0),
    dxfattribs={"layer": "ENTRANCE_MARKS", "color": 1},
)

print(f"마크 추가 완료!")

# 저장
doc.saveas(output_file)
print(f"\n저장 완료: {output_file}")

# 기존 마크 개수 확인
marks = [e for e in msp if e.dxftype() == "POINT" and e.dxf.layer == "ENTRANCE_MARKS"]
print(f"총 계단 마크: {len(marks)}개 (기존 15개 + 추가 1개 = 16개)")
