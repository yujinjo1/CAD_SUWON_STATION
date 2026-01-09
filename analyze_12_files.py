import ezdxf
from ezdxf.math import Vec2, Vec3

files = [
    (r"C:\Users\yujinjo\cad\FINAL\B1F_12.dxf", "B1F_12"),
    (r"C:\Users\yujinjo\cad\FINAL\B2F_12.dxf", "B2F_12"),
    (r"C:\Users\yujinjo\cad\FINAL\B3F_12.dxf", "B3F_12"),
    (r"C:\Users\yujinjo\cad\FINAL\B4F_12.dxf", "B4F_12")
]

stair_layers = ["AA-MKXS-PATT", "AA-PATT-LIN1", "AA-STXM-STRS"]

for file_path, file_name in files:
    print(f"\n{'='*60}")
    print(f"{file_name}")
    print(f"{'='*60}")

    doc = ezdxf.readfile(file_path)
    msp = doc.modelspace()

    # 모든 레이어 확인
    all_layers = set()
    for e in msp:
        if e.dxftype() == "LINE":
            all_layers.add(e.dxf.layer)

    print(f"\n파일의 모든 LINE 레이어: {len(all_layers)}개")
    for layer in sorted(all_layers):
        print(f"  - {layer}")

    # 계단 레이어의 선분 분석
    print(f"\n계단 레이어 선분 분석:")

    for layer_name in stair_layers:
        lines = []
        for e in msp:
            if e.dxftype() == "LINE" and e.dxf.layer.upper() == layer_name.upper():
                length = Vec3(e.dxf.start).distance(Vec3(e.dxf.end))
                lines.append(length)

        if lines:
            print(f"\n  [{layer_name}]: {len(lines)}개 선분")

            # 길이별 그룹화
            length_groups = {}
            for length in lines:
                length_rounded = round(length, 1)
                if length_rounded not in length_groups:
                    length_groups[length_rounded] = 0
                length_groups[length_rounded] += 1

            for length in sorted(length_groups.keys()):
                print(f"    길이 {length}m: {length_groups[length]}개")
        else:
            print(f"\n  [{layer_name}]: 선분 없음")

    # 특정 길이 계단 찾기
    target_lengths = [2.8, 4.8066, 3.0, 3.3]
    print(f"\n특정 길이 계단 검색 (±0.2 오차):")

    for target_length in target_lengths:
        matching_lines = []
        for e in msp:
            if e.dxftype() != "LINE":
                continue
            if e.dxf.layer.upper() not in [x.upper() for x in stair_layers]:
                continue

            length = Vec3(e.dxf.start).distance(Vec3(e.dxf.end))
            if abs(length - target_length) < 0.2:
                mid = Vec2((e.dxf.start.x + e.dxf.end.x) / 2,
                          (e.dxf.start.y + e.dxf.end.y) / 2)
                matching_lines.append((length, mid, e.dxf.layer))

        if matching_lines:
            print(f"\n  길이 {target_length}m: {len(matching_lines)}개 발견")
            # 처음 5개만 표시
            for i, (length, mid, layer) in enumerate(matching_lines[:5]):
                print(f"    [{i+1}] 길이={length:.3f}, 위치=({mid.x:.2f}, {mid.y:.2f}), 레이어={layer}")
            if len(matching_lines) > 5:
                print(f"    ... 외 {len(matching_lines)-5}개")
        else:
            print(f"\n  길이 {target_length}m: 없음")
