# -*- coding: utf-8 -*-
# stairs_only 파일들에 대해 detector_final의 기능을 실행
import ezdxf
from ezdxf.math import Vec2, Vec3
import math
from collections import deque
from datetime import datetime
import os
import sys

# detector_final.py의 클래스 import (동일 디렉토리에 있어야 함)
sys.path.insert(0, r"C:\Users\yujinjo\cad")
from detector_final import StairEscalatorElevatorDetector, find_escalator_start_point

def process_file(input_file, output_dir):
    """단일 DXF 파일 처리"""
    print(f"\n{'='*60}")
    print(f"[처리 시작] {os.path.basename(input_file)}")
    print(f"{'='*60}")

    try:
        doc = ezdxf.readfile(input_file)
        msp = doc.modelspace()

        # --- 계단에 사용할 레이어 (AA-STXM-STRS, AA-STXS만 있음) ---
        stair_layers = ["AA-STXM-STRS", "AA-STXS"]
        ignore_layers = ["AA-MKXS-TEXT", "AA-MKXS-SYMB"]

        stair_lines = [
            e
            for e in msp
            if e.dxftype() == "LINE"
            and e.dxf.layer.upper() in [x.upper() for x in stair_layers]
            and e.dxf.layer.upper() not in [x.upper() for x in ignore_layers]
        ]

        print(f"[INFO] 계단 라인 수: {len(stair_lines)}개")

        # 스케일 추정 + 계단 필터 거리 반영
        StairEscalatorElevatorDetector.SCALE = (
            StairEscalatorElevatorDetector.estimate_scale(stair_lines)
        )
        StairEscalatorElevatorDetector.apply_scale()

        print(f"[INFO] SCALE = {StairEscalatorElevatorDetector.SCALE:.3f}")
        print(
            f"[INFO] NEIGHBOR_DISTANCE = {StairEscalatorElevatorDetector.NEIGHBOR_DISTANCE:.3f}"
        )
        print(
            f"[INFO] CLUSTER_DISTANCE = {StairEscalatorElevatorDetector.CLUSTER_DISTANCE:.3f}"
        )

        # --- 전체 LINE (에스컬레이터/엘리베이터는 레이어 안 가리고 탐색) ---
        all_lines = [e for e in msp if e.dxftype() == "LINE"]

        # =====================================================
        # 에스컬레이터 검출
        # =====================================================
        pair_centers, pair_lines = (
            StairEscalatorElevatorDetector.detect_escalator_pairs(all_lines)
        )
        single_centers, single_lines = (
            StairEscalatorElevatorDetector.detect_escalator_single(all_lines)
        )
        legacy_centers, legacy_lines = (
            StairEscalatorElevatorDetector.detect_escalator_legacy(all_lines)
        )

        # center 후보 통합
        all_centers_vec2 = pair_centers + single_centers + legacy_centers

        # center 후보가 여러 개 겹치므로, 일정 거리 이내는 하나로 합침
        esc_data = StairEscalatorElevatorDetector.cluster_escalator_centers(
            all_centers_vec2
        )
        print(f"[ESC] 최종 에스컬레이터 개수(중복 제거 후): {len(esc_data)}")

        # =====================================================
        # 계단 검출
        # =====================================================
        groups = StairEscalatorElevatorDetector.find_parallel_groups(stair_lines)
        groups = StairEscalatorElevatorDetector.split_large_groups(groups)
        clusters = StairEscalatorElevatorDetector.cluster_groups(groups)
        print(f"[STAIR] 그룹: {len(groups)}개, 클러스터: {len(clusters)}개")

        # =====================================================
        # 엘레베이터 검출
        # =====================================================
        elevator_entrances = StairEscalatorElevatorDetector.detect_elevator_entrance(
            all_lines, StairEscalatorElevatorDetector.SCALE
        )

        shortline_elevators = (
            StairEscalatorElevatorDetector.detect_elevator_by_short_line(
                all_lines, StairEscalatorElevatorDetector.SCALE
            )
        )
        print(f"[ELEV] X자+짧은선 기반 엘리베이터: {len(shortline_elevators)}개")

        # 엘리베이터 좌표 리스트 생성
        elevator_entrance_points = [(ex, ey) for ex, ey, _ in elevator_entrances]
        elevator_entrance_points.extend(shortline_elevators)
        elevator_boxes = [box_lines for _, _, box_lines in elevator_entrances]

        # =====================================================
        # 엘레베이터 근처 에스컬레이터 제거
        # =====================================================
        MIN_DISTANCE_ELEV_ESC = 2000 * (StairEscalatorElevatorDetector.SCALE or 1.0)
        filtered_esc_data = []

        for cx, cy, steps in esc_data:
            too_close = False
            for ex, ey in elevator_entrance_points:
                dist = math.sqrt((cx - ex) ** 2 + (cy - ey) ** 2)
                if dist < MIN_DISTANCE_ELEV_ESC:
                    too_close = True
                    break

            if not too_close:
                filtered_esc_data.append((cx, cy, steps))

        removed_count = len(esc_data) - len(filtered_esc_data)
        esc_data = filtered_esc_data
        print(
            f"[ESC] 엘레베이터 근처 에스컬레이터 {removed_count}개 제거, 최종: {len(esc_data)}개"
        )

        # --- 기존 마크 삭제 ---
        for e in list(msp):
            if (
                e.dxftype() in ("POINT", "CIRCLE")
                and e.dxf.layer
                in ["ENTRANCE_MARKS", "ESCALATOR_MARKS", "ELEVATOR_MARKS"]
            ):
                msp.delete_entity(e)
            if (
                e.dxftype() == "LINE"
                and e.dxf.layer in ["ESCALATOR_DETECTED", "ELEVATOR_BOX"]
            ):
                msp.delete_entity(e)

        # --- 레이어 생성 ---
        if "ENTRANCE_MARKS" not in doc.layers:
            doc.layers.add("ENTRANCE_MARKS", color=1)  # 빨강 (계단)
        if "ESCALATOR_MARKS" not in doc.layers:
            doc.layers.add("ESCALATOR_MARKS", color=5)  # 파랑 (에스컬레이터)
        if "ELEVATOR_MARKS" not in doc.layers:
            doc.layers.add("ELEVATOR_MARKS", color=2)  # 노란색 (엘레베이터)
        if "ELEVATOR_BOX" not in doc.layers:
            doc.layers.add("ELEVATOR_BOX", color=2)
        if "ESCALATOR_DETECTED" not in doc.layers:
            doc.layers.add("ESCALATOR_DETECTED", color=5)

        # --- 에스컬레이터 표시 ---
        for cx, cy, steps in esc_data:
            step_sample = steps[::10] if len(steps) > 10 else steps
            for step in step_sample:
                mid = StairEscalatorElevatorDetector.get_midpoint(step)
                msp.add_point(
                    (mid.x, mid.y, 0.0),
                    dxfattribs={"layer": "ESCALATOR_MARKS", "color": 5},
                )

        # --- 계단 중심 표시 ---
        for c in clusters:
            lines = [l for g in c for l in g]
            pt = StairEscalatorElevatorDetector.get_center(lines)
            msp.add_point(
                (pt.x, pt.y, 0.0),
                dxfattribs={"layer": "ENTRANCE_MARKS", "color": 1},
            )

        # --- 엘레베이터 입구 표시 ---
        for ex, ey in elevator_entrance_points:
            msp.add_point(
                (ex, ey, 0.0),
                dxfattribs={"layer": "ELEVATOR_MARKS", "color": 2},
            )

        # --- 엘레베이터 사각형 표시 ---
        for box_lines in elevator_boxes:
            for line in box_lines:
                msp.add_line(
                    (line.dxf.start.x, line.dxf.start.y),
                    (line.dxf.end.x, line.dxf.end.y),
                    dxfattribs={"layer": "ELEVATOR_BOX", "color": 2},
                )

        # --- 저장 ---
        base_name = os.path.splitext(os.path.basename(input_file))[0]
        timestamp = datetime.now().strftime("%Y%m%d")
        out_path = os.path.join(output_dir, f"auto_detect_final_{base_name}_{timestamp}.dxf")
        doc.saveas(out_path)

        print(f"[OK] 저장 완료: {os.path.basename(out_path)}")
        print(f"  - 계단: {len(clusters)}개")
        print(f"  - 에스컬레이터: {len(esc_data)}개")
        print(f"  - 엘레베이터: {len(elevator_entrance_points)}개")

        return True

    except Exception as e:
        print(f"[ERROR] {os.path.basename(input_file)} 처리 실패: {e}")
        import traceback
        traceback.print_exc()
        return False


def main():
    # 처리할 파일들
    input_files = [
        r"C:\Users\yujinjo\cad\B2F_2_stairs_only.dxf",
        r"C:\Users\yujinjo\cad\B3F_stairs_only.dxf",
        r"C:\Users\yujinjo\cad\B4F_stairs_only.dxf"
    ]

    output_dir = r"C:\Users\yujinjo\cad\OUTPUT"
    os.makedirs(output_dir, exist_ok=True)

    print(f"\n{'#'*60}")
    print(f"# 계단 검출기 실행")
    print(f"# 출력 폴더: {output_dir}")
    print(f"{'#'*60}\n")

    success_count = 0
    fail_count = 0

    for input_file in input_files:
        if not os.path.exists(input_file):
            print(f"[건너뛰기] {os.path.basename(input_file)} 파일이 존재하지 않습니다")
            fail_count += 1
            continue

        if process_file(input_file, output_dir):
            success_count += 1
        else:
            fail_count += 1

    print(f"\n{'#'*60}")
    print(f"# 처리 완료")
    print(f"# 성공: {success_count}개 | 실패: {fail_count}개")
    print(f"{'#'*60}\n")


if __name__ == "__main__":
    main()
