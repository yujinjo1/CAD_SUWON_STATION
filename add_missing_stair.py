import ezdxf
from ezdxf.math import Vec2
import shutil
from datetime import datetime

# 원본 파일 복사 (백업)
input_file = r"C:\Users\yujinjo\cad\OUTPUT\auto_detect_final_B1F _2_filtered_no_lin3_20251212_135720.dxf"
timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
output_file = rf"C:\Users\yujinjo\cad\OUTPUT\auto_detect_final_B1F _2_filtered_no_lin3_COMPLETE_{timestamp}.dxf"

# 파일 읽기
doc = ezdxf.readfile(input_file)
msp = doc.modelspace()

# 누락된 계단 위치 (3.7 길이 계단, 12개 선분)
# 사용자가 ID로 확인한 끝점: (114.1574, 106.8538)
# 실제 중점: (114.16, 108.70)
# 끝선의 중점 (target_point에 가까운 쪽)
missing_stair_point = (114.16, 106.85)  # 사용자가 확인한 끝점 사용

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
print(f"총 계단 마크: {len(marks)}개 (기존 34개 + 추가 1개 = 35개)")
