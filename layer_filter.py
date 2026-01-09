import ezdxf
import os

input_file = r"C:\Users\yujinjo\cad\B1F _2.dxf"
output_file = r"C:\Users\yujinjo\cad\B1F _2_filtered.dxf"

# 유지할 레이어들
keep_layers = [
    "AA-STXM-STRS",
    "AA-PATT-LIN1",
    "AA-MKXS-PATT",
    "AA-STXS",
    "AA-LIN3"
]

# 대소문자 구분 없이 비교하기 위해 대문자로 변환
keep_layers_upper = [layer.upper() for layer in keep_layers]

doc = ezdxf.readfile(input_file)
msp = doc.modelspace()

# 삭제할 엔티티 찾기
to_delete = []
for entity in msp:
    if hasattr(entity.dxf, 'layer'):
        if entity.dxf.layer.upper() not in keep_layers_upper:
            to_delete.append(entity)

# 엔티티 삭제
deleted_count = 0
for entity in to_delete:
    msp.delete_entity(entity)
    deleted_count += 1

print(f"[삭제] {deleted_count}개 엔티티 삭제됨")

# 남은 레이어 확인
remaining_layers = set()
for entity in msp:
    if hasattr(entity.dxf, 'layer'):
        remaining_layers.add(entity.dxf.layer)

print(f"[남은 레이어] {sorted(remaining_layers)}")

# 저장
doc.saveas(output_file)
print(f"[저장 완료] {output_file}")
