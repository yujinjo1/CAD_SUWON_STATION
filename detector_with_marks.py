import ezdxf
from ezdxf.math import Vec2
import math
from collections import deque
import os
from datetime import datetime
import sys
from types import SimpleNamespace

# =========================
#  예외 핸들러
# =========================
def exception_handler(exctype, value, tb):
    print(f"오류가 발생했습니다: {exctype.__name__}: {value}")
    import traceback as traceback_mod
    traceback_mod.print_tb(tb)

sys.excepthook = exception_handler


# =========================
#  Polyline → Line 세그먼트 변환용
# =========================
class _DXFPoint:
    def __init__(self, x, y):
        self.x = float(x)
        self.y = float(y)

class _FakeLine:
    """POLYLINE/LWPOLYLINE 을 강제로 LINE처럼 보이게 만드는 객체"""
    def __init__(self, x1, y1, x2, y2):
        self.dxf = SimpleNamespace(start=_DXFPoint(x1, y1), end=_DXFPoint(x2, y2))


# =========================
#  Stair / Escalator / Elevator Detector
# =========================
class StairEscalatorElevatorDetector:

    MIN_LINES_IN_STAIR = 10
    PARALLEL_ANGLE_TOLERANCE = 5.0
    NEIGHBOR_DISTANCE = 200.0
    CLUSTER_DISTANCE = 1500.0
    MAX_GROUP_SIZE = 30

    ESCALATOR_HANDRAIL_LENGTH = 9635.0
    HANDRAIL_TOLERANCE = 50.0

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
    def get_length(line):
        """✔ Vec3 사용 제거 — Polyline 세그먼트 오류 해결"""
        x1, y1 = line.dxf.start.x, line.dxf.start.y
        x2, y2 = line.dxf.end.x, line.dxf.end.y
        return math.dist((x1, y1), (x2, y2))

    @staticmethod
    def are_parallel(line1, line2, tolerance_deg=5.0):
        dir1 = StairEscalatorElevatorDetector.get_direction(line1)
        dir2 = StairEscalatorElevatorDetector.get_direction(line2)
        dot = abs(dir1.dot(dir2))
        tolerance_rad = tolerance_deg * math.pi / 180.0
        return dot > math.cos(tolerance_rad)

    @staticmethod
    def are_close(line1, line2, max_distance):
        mid1 = StairEscalatorElevatorDetector.get_midpoint(line1)
        mid2 = StairEscalatorElevatorDetector.get_midpoint(line2)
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
                curr = queue.popleft()
                curr_line = lines[curr]

                for j, other in enumerate(lines):
                    if j in visited:
                        continue

                    if (StairEscalatorElevatorDetector.are_parallel(curr_line, other, StairEscalatorElevatorDetector.PARALLEL_ANGLE_TOLERANCE)
                        and StairEscalatorElevatorDetector.are_close(curr_line, other, StairEscalatorElevatorDetector.NEIGHBOR_DISTANCE)):
                        visited.add(j)
                        queue.append(j)
                        group.append(other)

            if len(group) >= StairEscalatorElevatorDetector.MIN_LINES_IN_STAIR:
                groups.append(group)

        return groups

    @staticmethod
    def cluster_groups(groups):
        """그룹 중심끼리 가까운 것들 클러스터링"""
        clusters = []
        centers = []

        for g in groups:
            mids = [StairEscalatorElevatorDetector.get_midpoint(line) for line in g]
            cx = sum(m.x for m in mids) / len(mids)
            cy = sum(m.y for m in mids) / len(mids)
            centers.append((cx, cy, g))

        visited = set()
        for i, (x1, y1, g1) in enumerate(centers):
            if i in visited:
                continue
            visited.add(i)
            cluster = [g1]

            for j, (x2, y2, g2) in enumerate(centers):
                if j in visited:
                    continue
                if math.dist((x1, y1), (x2, y2)) < StairEscalatorElevatorDetector.CLUSTER_DISTANCE:
                    visited.add(j)
                    cluster.append(g2)

            clusters.append(cluster)

        return clusters


# =========================
#  DXF 저장 + 원 그리기
# =========================
def draw_circle_on_group(doc, msp, group, radius=150):
    """계단 그룹의 평균 중심에 원을 그림"""
    mids = []
    for line in group:
        mid = StairEscalatorElevatorDetector.get_midpoint(line)
        mids.append(mid)

    cx = sum(p.x for p in mids) / len(mids)
    cy = sum(p.y for p in mids) / len(mids)

    msp.add_circle((cx, cy), radius, dxfattribs={"layer": "DETECTED_MARK"})


# =========================
#  POLYLINE → 세그먼트 변환
# =========================
def extract_all_lines(doc):
    msp = doc.modelspace()
    segments = []

    for e in msp:
        if e.dxftype() == "LINE":
            segments.append(_FakeLine(e.dxf.start.x, e.dxf.start.y,
                                      e.dxf.end.x, e.dxf.end.y))

        elif e.dxftype() in ("LWPOLYLINE", "POLYLINE"):
            pts = e.get_points("xy") if e.dxftype() == "LWPOLYLINE" else [v.dxf.location for v in e.vertices]
            for i in range(len(pts) - 1):
                x1, y1 = pts[i]
                x2, y2 = pts[i+1]
                segments.append(_FakeLine(x1, y1, x2, y2))

    return segments


# =========================
#  MAIN
# =========================
def main():
    input_path = r"C:\Users\yujinjo\cad\B1F_2.dxf"
    print(f">> DXF 로드: {input_path}")

    doc = ezdxf.readfile(input_path)
    msp = doc.modelspace()

    # ---- 선 세그먼트 수집 ----
    segments = extract_all_lines(doc)
    print(f">> 총 세그먼트 수: {len(segments)}")

    # ---- 계단 후보 군집 ----
    stair_groups = StairEscalatorElevatorDetector.find_parallel_groups(segments)
    print(f">> 평행/근접 기반 계단 그룹 수: {len(stair_groups)}")

    clusters = StairEscalatorElevatorDetector.cluster_groups(stair_groups)
    print(f">> 최종 계단 클러스터 수: {len(clusters)}")

    # ---- 원 표시 ----
    for idx, cluster in enumerate(clusters):
        for group in cluster:
            draw_circle_on_group(doc, msp, group, radius=250)

    # ---- 저장 ----
    out_dir = r"C:\Users\yujinjo\cad\output"
    os.makedirs(out_dir, exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S")

    out_path = os.path.join(out_dir, f"B1F_2_detected_{timestamp}.dxf")
    doc.saveas(out_path)

    print(f">> 저장 완료: {out_path}")


if __name__ == "__main__":
    main()
