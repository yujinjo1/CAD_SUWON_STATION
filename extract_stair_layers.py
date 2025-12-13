# -*- coding: utf-8 -*-
# AA-STXM-STRS, AA-STXS 레이어만 추출
import ezdxf
import os

# 처리할 파일들
input_files = [
    "B2F_2.dxf",
    "B4F.dxf",
    "B3F.dxf"
]

# 유지할 레이어들 (계단 관련만)
keep_layers = [
    "AA-STXM-STRS",
    "AA-STXS"
]

# 대소문자 구분 없이 비교하기 위해 대문자로 변환
keep_layers_upper = [layer.upper() for layer in keep_layers]

for filename in input_files:
    input_path = os.path.join(r"C:\Users\yujinjo\cad", filename)

    # 파일이 존재하는지 확인
    if not os.path.exists(input_path):
        print(f"[건너뛰기] {filename} 파일이 존재하지 않습니다")
        continue

    # 출력 파일명 생성
    base_name = os.path.splitext(filename)[0]
    output_path = os.path.join(r"C:\Users\yujinjo\cad", f"{base_name}_stairs_only.dxf")

    try:
        print(f"\n[처리 중] {filename}")

        # DXF 파일 읽기
        doc = ezdxf.readfile(input_path)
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

        print(f"  - 삭제된 엔티티: {deleted_count}개")

        # 남은 레이어 확인
        remaining_layers = set()
        entity_count = 0
        for entity in msp:
            if hasattr(entity.dxf, 'layer'):
                remaining_layers.add(entity.dxf.layer)
                entity_count += 1

        print(f"  - 남은 레이어: {sorted(remaining_layers)}")
        print(f"  - 남은 엔티티: {entity_count}개")

        # 저장
        doc.saveas(output_path)
        print(f"  - 저장 완료: {os.path.basename(output_path)}")

    except Exception as e:
        print(f"[ERROR] {filename} 처리 실패: {e}")

print("\n[완료] 모든 파일 처리 완료!")
