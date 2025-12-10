#내외벽 구분 없음, 에스컬레이터, 엘리베이터 등 레이어 그룹 없음
import ezdxf
import os

input_folder = "suwon_station_output/e"
#output_folder = "유니티/3Dmodeling/Assets/Data"
output_folder = "suwon_station_output/e"
os.makedirs(output_folder, exist_ok=True)

filenames = [f for f in os.listdir(input_folder) if f.lower().endswith(".dxf")]

for filename in filenames:
    dxf_path = os.path.join(input_folder, filename)
    txt_name = os.path.splitext(filename)[0] + ".txt"
    output_path = os.path.join(output_folder, txt_name)

    try:
        doc = ezdxf.readfile(dxf_path)
        msp = doc.modelspace()

        off_layers = [layer.dxf.name for layer in doc.layers if layer.is_off()]

        lines = []
        polylines = []
        stair_point = []
        door_points = []
        elevator_points = []
        escalator_points = []

        for entity in msp.query("LWPOLYLINE POLYLINE LINE POINT"):
            if entity.dxf.layer in off_layers:
                continue
            
            if entity.dxftype() == "LINE":
                start = entity.dxf.start
                end = entity.dxf.end
                lines.append(f"{start.x},{start.y},{end.x},{end.y}")
            elif entity.dxftype() == "LWPOLYLINE":
                points = [(p[0], p[1]) for p in entity]
                polylines.append(points)
            elif entity.dxftype() == "POLYLINE":
                poly_points = [v.dxf.location for v in entity.vertices]
                polylines.append([(p.x, p.y) for p in poly_points])
            elif entity.dxftype() == "POINT":
                layer = entity.dxf.layer.lower()
                point = entity.dxf.location
                if "entrance" in layer:
                    stair_point.append(f"{point.x},{point.y}")
                elif "door" in layer:
                    door_points.append(f"{point.x},{point.y}")
                elif "A-MARKER-ELEV" in layer:
                    elevator_points.append(f"{point.x},{point.y}")
                elif "escalator" in layer: 
                    escalator_points.append(f"{point.x},{point.y}")


        with open(output_path, "w") as f:
            f.write("LINES\n")
            f.write("\n".join(lines) + "\n")
            f.write("POLYLINES\n")
            for poly in polylines:
                f.write(",".join([f"{p[0]},{p[1]}" for p in poly]) + "\n")
            f.write("STAIRS\n")
            f.write("\n".join(stair_point) + "\n")
            f.write("ELEVATORS\n")
            f.write("\n".join(elevator_points) + "\n")
            f.write("ESCALATORS\n")
            f.write("\n".join(escalator_points) + "\n")
            f.write("DOORS\n")
            f.write("\n".join(door_points) + "\n")

        print(f"\n✅ {filename} 처리 완료 → {txt_name}")
    except Exception as e:
        print(f"❌ {filename} 처리 실패: {e}")
