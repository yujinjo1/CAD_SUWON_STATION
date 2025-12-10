import ezdxf

input_file = r"C:\Users\yujinjo\cad\B1F _2_filtered.dxf"
output_file = r"C:\Users\yujinjo\cad\B1F _2_filtered_no_lin3.dxf"

doc = ezdxf.readfile(input_file)
msp = doc.modelspace()

# AA-LIN3 레이어 엔티티 삭제
to_delete = []
for entity in msp:
    if hasattr(entity.dxf, 'layer'):
        if entity.dxf.layer.upper() == "AA-LIN3":
            to_delete.append(entity)

deleted_count = len(to_delete)
for entity in to_delete:
    msp.delete_entity(entity)

print(f"[삭제] AA-LIN3 레이어에서 {deleted_count}개 엔티티 삭제됨")

# 남은 레이어 확인
remaining_layers = set()
for entity in msp:
    if hasattr(entity.dxf, 'layer'):
        remaining_layers.add(entity.dxf.layer)

print(f"[남은 레이어] {sorted(remaining_layers)}")

# 저장
doc.saveas(output_file)
print(f"[저장 완료] {output_file}")
