import ezdxf
from ezdxf.math import Vec2, Vec3
import math
from collections import deque
import os
from datetime import datetime

# 디버그 타깃 위치
DEBUG_TARGET = Vec3(47.6261, 132.5540, 0)
DEBUG_RADIUS = 5.0  # 5mm 이내면 타깃으로 간주

class StairDetector:
    """계단 검출기 (디버그 버전)"""

    MIN_LINES_IN_STAIR = 10
    PARALLEL_ANGLE_TOLERANCE = 5.0
    NEIGHBOR_DISTANCE = 200.0
    MAX_GROUP_SIZE = 30

    @staticmethod
    def get_direction(line):
        start = Vec2(line.dxf.start.x, line.dxf.start.y)
        end = Vec2(line.dxf.end.x, line.dxf.end.y)
        diff = end - start
        if diff.magnitude < 1e-10:
            return Vec2(1, 0)
        return diff.normalize()

    @staticmethod
    def get_midpoint(line):
        start = Vec2(line.dxf.start.x, line.dxf.start.y)
        end = Vec2(line.dxf.end.x, line.dxf.end.y)
        return (start + end) * 0.5

    @staticmethod
    def are_parallel(line1, line2, tolerance_deg=5.0):
        dir1 = StairDetector.get_direction(line1)
        dir2 = StairDetector.get_direction(line2)
        dot = abs(dir1.dot(dir2))
        tolerance_rad = tolerance_deg * math.pi / 180.0
        return dot > math.cos(tolerance_rad)

    @staticmethod
    def are_close(line1, line2, max_distance):
        mid1 = StairDetector.get_midpoint(line1)
        mid2 = StairDetector.get_midpoint(line2)
        return mid1.distance(mid2) < max_distance

    @staticmethod
    def find_parallel_groups(lines):
        groups = []
        visited = set()

        for i, start_line in enumerate(lines):
            if i in visited:
                continue

            group = [start_line]
            visited.add(i)
            queue = deque([i])

            while queue:
                curr_idx = queue.popleft()
                curr_line = lines[curr_idx]

                for j, other_line in enumerate(lines):
                    if j in visited:
                        continue

                    if (StairDetector.are_parallel(curr_line, other_line) and
                        StairDetector.are_close(curr_line, other_line, StairDetector.NEIGHBOR_DISTANCE)):
                        group.append(other_line)
                        visited.add(j)
                        queue.append(j)

            if len(group) >= StairDetector.MIN_LINES_IN_STAIR:
                groups.append(group)

        return groups

    @staticmethod
    def split_large_groups(groups):
        result = []

        for group in groups:
            if len(group) <= StairDetector.MAX_GROUP_SIZE:
                result.append(group)
            else:
                used = set()
                for i, line1 in enumerate(group):
                    if i in used:
                        continue

                    subgroup = [line1]
                    used.add(i)
                    mid1 = StairDetector.get_midpoint(line1)

                    for j, line2 in enumerate(group):
                        if j in used or len(subgroup) >= StairDetector.MAX_GROUP_SIZE:
                            continue

                        mid2 = StairDetector.get_midpoint(line2)
                        if mid1.distance(mid2) < 1000.0:
                            subgroup.append(line2)
                            used.add(j)

                    if len(subgroup) >= StairDetector.MIN_LINES_IN_STAIR:
                        result.append(subgroup)

        return result

    @staticmethod
    def get_group_center(group):
        total_x = 0.0
        total_y = 0.0
        count = 0

        for line in group:
            total_x += line.dxf.start[0] + line.dxf.end[0]
            total_y += line.dxf.start[1] + line.dxf.end[1]
            count += 2

        return Vec3(total_x / count, total_y / count, 0)

    @staticmethod
    def get_start_point(group):
        if not group:
            return Vec3(0, 0, 0)

        direction = StairDetector.get_direction(group[0])
        perpendicular = Vec2(-direction.y, direction.x)

        min_projection = float('inf')
        start_point = None

        for line in group:
            mid = StairDetector.get_midpoint(line)
            projection = mid.dot(perpendicular)

            if projection < min_projection:
                min_projection = projection
                start_point = mid

        if start_point:
            return Vec3(start_point.x, start_point.y, 0)

        return StairDetector.get_group_center(group)


# === 메인 실행 ===
def main():
    print(f"=== 디버그: 타깃 위치 ({DEBUG_TARGET.x:.4f}, {DEBUG_TARGET.y:.4f}) 분석 ===\n")

    # DXF 파일 열기
    input_file = r"C:\Users\yujinjo\cad\B1F _2.dxf"
    doc = ezdxf.readfile(input_file)
    msp = doc.modelspace()

    # 레이어별 선분 수집
    stair_layers = ["AA-MKXS-PATT", "AA-PATT-LIN1", "AA-STXM-STRS"]
    stair_lines = []

    for entity in msp:
        if entity.dxftype() == 'LINE':
            layer = entity.dxf.layer.upper()
            if layer in [l.upper() for l in stair_layers]:
                stair_lines.append(entity)

    print(f"총 {len(stair_lines)}개 선분 분석\n")

    # 계단 검출
    stair_groups = StairDetector.find_parallel_groups(stair_lines)
    stair_groups = StairDetector.split_large_groups(stair_groups)

    print(f"{len(stair_groups)}개 계단 그룹 발견\n")

    # 타깃 위치에 가장 가까운 그룹 찾기
    target_group = None
    target_group_idx = -1
    min_distance = float('inf')

    for i, group in enumerate(stair_groups):
        start_point = StairDetector.get_start_point(group)
        distance = DEBUG_TARGET.distance(start_point)

        if distance < min_distance:
            min_distance = distance
            target_group = group
            target_group_idx = i

    if target_group and min_distance < DEBUG_RADIUS:
        print(f"[타깃 발견!]")
        print(f"  그룹 번호: {target_group_idx + 1}")
        print(f"  선분 개수: {len(target_group)}개")
        print(f"  시작점: ({StairDetector.get_start_point(target_group).x:.4f}, {StairDetector.get_start_point(target_group).y:.4f})")
        print(f"  타깃과의 거리: {min_distance:.4f}mm\n")

        # 해당 그룹의 선분들을 파란색으로 변경
        print(f"선분 {len(target_group)}개를 파란색으로 변경 중...")
        for line in target_group:
            line.dxf.color = 5  # 파란색 (5번)

        # 원도 파란색으로
        for entity in msp:
            if entity.dxftype() == 'CIRCLE' and entity.dxf.layer == 'ENTRANCE_MARKS':
                center = Vec3(entity.dxf.center)
                if DEBUG_TARGET.distance(center) < DEBUG_RADIUS:
                    entity.dxf.color = 5  # 파란색

        # 저장
        output_dir = r"C:\Users\yujinjo\cad\suwon_station_output"
        os.makedirs(output_dir, exist_ok=True)
        timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")
        output_file = os.path.join(output_dir, f"B1F_2_debug_{timestamp}.dxf")
        doc.saveas(output_file)

        print(f"\n[OK] 저장 완료: {output_file}")
        print(f"[OK] 타깃 계단의 선분들이 파란색으로 표시되었습니다!")

    else:
        print(f"[경고] 타깃 위치 근처에 계단을 찾지 못했습니다.")
        print(f"  가장 가까운 그룹과의 거리: {min_distance:.4f}mm")
        if target_group_idx >= 0:
            print(f"  가장 가까운 그룹: {target_group_idx + 1}번")
            print(f"  위치: ({StairDetector.get_start_point(target_group).x:.4f}, {StairDetector.get_start_point(target_group).y:.4f})")

if __name__ == "__main__":
    main()
