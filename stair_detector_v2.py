import ezdxf
from collections import defaultdict

# DXF 파일 열기
input_file = r"C:\Users\yujinjo\cad\B1F _2.dxf"
doc = ezdxf.readfile(input_file)
msp = doc.modelspace()

# 모든 LINE 엔티티 분석
print("=== DXF 파일 분석 ===")
print(f"파일: {input_file}\n")

# 레이어별 LINE 개수 세기
layer_lines = defaultdict(list)
all_lines = []

for entity in msp:
    if entity.dxftype() == 'LINE':
        all_lines.append(entity)
        layer_name = entity.dxf.layer
        layer_lines[layer_name].append(entity)

print(f"전체 LINE 개수: {len(all_lines)}\n")

# 레이어별 통계
print("레이어별 LINE 개수:")
sorted_layers = sorted(layer_lines.items(), key=lambda x: len(x[1]), reverse=True)
for layer_name, lines in sorted_layers[:20]:  # 상위 20개만
    print(f"  {layer_name}: {len(lines)}개")

print("\n관심 레이어 상세 분석:")
target_layers = ["AA-MKXS-PATT", "AA-PATT-LIN1", "AA-STXM-STRS"]

for layer_name in target_layers:
    if layer_name in layer_lines:
        lines = layer_lines[layer_name]
        print(f"\n[{layer_name}] {len(lines)}개 선분")

        # 처음 3개 선분 정보
        for i, line in enumerate(lines[:3]):
            start = line.dxf.start
            end = line.dxf.end
            length = ((end[0]-start[0])**2 + (end[1]-start[1])**2 + (end[2]-start[2])**2)**0.5
            print(f"  선분 {i+1}: 시작({start[0]:.1f}, {start[1]:.1f}) -> 끝({end[0]:.1f}, {end[1]:.1f}), 길이: {length:.1f}mm")
