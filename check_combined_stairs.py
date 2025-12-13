import ezdxf
from ezdxf.math import Vec2, Vec3
import math

def get_length(line):
    return Vec3(line.dxf.start).distance(Vec3(line.dxf.end))

def get_midpoint(line):
    s = Vec2(line.dxf.start.x, line.dxf.start.y)
    e = Vec2(line.dxf.end.x, line.dxf.end.y)
    return (s + e) * 0.5

# 파일 읽기
doc = ezdxf.readfile(r"C:\Users\yujinjo\cad\B1F _2_filtered_no_lin3.dxf")
msp = doc.modelspace()

# 모든 계단 레이어
stair_layers = ["AA-MKXS-PATT", "AA-PATT-LIN1", "AA-STXM-STRS"]

print("="*60)
print("레이어별 3.3, 3.7 길이 선분 분석")
print("="*60)

for layer in stair_layers:
    lines = [
        e for e in msp
        if e.dxftype() == "LINE" and e.dxf.layer.upper() == layer.upper()
    ]

    # 3.3, 3.7 길이 선분 찾기
    lines_33 = [l for l in lines if abs(get_length(l) - 3.3) < 0.2]
    lines_37 = [l for l in lines if abs(get_length(l) - 3.7) < 0.2]

    print(f"\n레이어: {layer}")
    print(f"  전체 선분: {len(lines)}개")
    print(f"  길이 3.3: {len(lines_33)}개")
    print(f"  길이 3.7: {len(lines_37)}개")

    # 위치 출력 (처음 3개)
    if lines_33:
        print(f"  3.3 길이 선분 위치:")
        for i, line in enumerate(lines_33[:3]):
            mid = get_midpoint(line)
            print(f"    [{i+1}] ({mid.x:.2f}, {mid.y:.2f})")

    if lines_37:
        print(f"  3.7 길이 선분 위치:")
        for i, line in enumerate(lines_37[:3]):
            mid = get_midpoint(line)
            print(f"    [{i+1}] ({mid.x:.2f}, {mid.y:.2f})")

print("\n" + "="*60)
print("전체 합계")
print("="*60)

# 모든 레이어 합쳐서
all_stair_lines = [
    e for e in msp
    if e.dxftype() == "LINE"
    and e.dxf.layer.upper() in [x.upper() for x in stair_layers]
]

all_33 = [l for l in all_stair_lines if abs(get_length(l) - 3.3) < 0.2]
all_37 = [l for l in all_stair_lines if abs(get_length(l) - 3.7) < 0.2]

print(f"모든 레이어 합계:")
print(f"  길이 3.3: {len(all_33)}개")
print(f"  길이 3.7: {len(all_37)}개")

# 특정 위치 근처의 선분 찾기
print("\n" + "="*60)
print("특정 위치(58.58, 95.75) 근처 선분 검색")
print("="*60)

target_pos = Vec2(58.58, 95.75)
search_radius = 10.0  # 10 단위 반경

nearby_lines = []
for line in all_stair_lines:
    mid = get_midpoint(line)
    if mid.distance(target_pos) < search_radius:
        nearby_lines.append((line, mid, get_length(line)))

print(f"{search_radius} 반경 내 선분: {len(nearby_lines)}개")

for i, (line, mid, length) in enumerate(nearby_lines[:10]):
    print(f"  [{i+1}] 레이어: {line.dxf.layer:20s} 위치: ({mid.x:.2f}, {mid.y:.2f}) 길이: {length:.3f}")
