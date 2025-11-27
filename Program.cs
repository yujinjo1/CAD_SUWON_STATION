using System;
using System.Collections.Generic;
using System.IO;
using System.Linq;
using netDxf;
using netDxf.Entities;
using netDxf.Tables;
using Vector2 = netDxf.Vector2;
using Vector3 = netDxf.Vector3;

public class DxfModifier
{
    // 알고리즘을 위한 설정값
    const int MinLinesInStairGroup = 5; 
    const double ParallelAngleTolerance = 5.0; 
    const double ClusterDistanceThreshold = 8000.0;
    const double NeighborDistanceThreshold = 1000.0; 
    const double BoundingLineSearchMargin = 600.0; 
    const double MinBoundingLineLengthRatio = 0.7; 
    const string StairLayerName = "AA-STXM-STRS";
    const string PatternLayerName = "AA-PATT-LIN1";
    
    // 에스컬레이터 손잡이 감지를 위한 설정값
    const double EscalatorHandrailLength = 9635.1764;
    const double HandrailLengthTolerance = 50.0; // 길이 허용오차
    const double HandrailPerpendicularTolerance = 10.0; // 수직 각도 허용오차
    
    // 양쪽 손잡이 타입 에스컬레이터 감지를 위한 설정값
    const double MinHandrailLength = 3000.0; // 최소 손잡이 길이 (증가)
    const double MaxHandrailDistance = 2500.0; // 양쪽 손잡이 사이 최대 거리
    const double MinHandrailDistance = 1000.0; // 양쪽 손잡이 사이 최소 거리
    
    // 추가 에스컬레이터 패턴 감지를 위한 설정값
    const double ShorterHandrailLength = 2000.0; // 더 짧은 손잡이 길이
    const double MinStepsForSimplifiedEscalator = 3; // 간소화된 에스컬레이터 최소 계단 수
    const double MaxStepsForSimplifiedEscalator = 5; // 간소화된 에스컬레이터 최대 계단 수

    public static void Main(string[] args)
    {
        string inputFile = @"D:\B1F.dxf";
        string outputFolder = @"D:\suwon_station_output";
        string outputFileName = $"{Path.GetFileNameWithoutExtension(inputFile)}_modified_v22_less_cluster.dxf";
        string outputFile = Path.Combine(outputFolder, outputFileName);

        if (!Directory.Exists(outputFolder))
        {
            Directory.CreateDirectory(outputFolder);
        }

        try
        {
            Console.WriteLine($"입력 파일: {inputFile}");
            DxfDocument doc = DxfDocument.Load(inputFile);
            Console.WriteLine("DXF 파일을 성공적으로 불러왔습니다.");

            List<Line> allLines = doc.Entities.Lines.ToList();
            
            List<Line> filteredLinesByLayer = allLines
                .Where(line => line.Layer != null && line.Layer.Name.Equals(StairLayerName, StringComparison.OrdinalIgnoreCase))
                .ToList();
            
            Console.WriteLine($"총 {allLines.Count}개의 선 중 '{StairLayerName}' 레이어에 속한 {filteredLinesByLayer.Count}개의 선을 분석합니다.");
            
            HashSet<Line> visitedLines = new HashSet<Line>();
            List<List<Line>> initialStairGroups = new List<List<Line>>();

            foreach (var line in filteredLinesByLayer)
            {
                if (visitedLines.Contains(line)) continue;
                List<Line> currentGroup = new List<Line>();
                Queue<Line> queue = new Queue<Line>();
                queue.Enqueue(line);
                visitedLines.Add(line);

                while (queue.Count > 0)
                {
                    Line currentLine = queue.Dequeue();
                    currentGroup.Add(currentLine);
                    foreach (var potentialNeighbor in filteredLinesByLayer)
                    {
                        if (visitedLines.Contains(potentialNeighbor)) continue;
                        if (IsNeighbor(currentLine, potentialNeighbor))
                        {
                            visitedLines.Add(potentialNeighbor);
                            queue.Enqueue(potentialNeighbor);
                        }
                    }
                }
                
                if (currentGroup.Count >= MinLinesInStairGroup && HasBoundingLines(currentGroup, allLines))
                {
                    initialStairGroups.Add(currentGroup);
                }
            }
            Console.WriteLine($"{initialStairGroups.Count}개의 최종 계단 그룹을 발견했습니다.");

            List<List<List<Line>>> stairSets = ClusterGroups(initialStairGroups);
            Console.WriteLine($"클러스터링 후, {stairSets.Count}개의 최종 계단 세트를 확인했습니다.");

            // 에스컬레이터 손잡이 기반 감지
            List<List<Line>> escalatorGroups = FindEscalatorsByHandrail(filteredLinesByLayer);
            Console.WriteLine($"손잡이 기반으로 {escalatorGroups.Count}개의 에스컬레이터를 추가로 발견했습니다.");
            
            // AA-PATT-LIN1 레이어에서 계단 패턴 감지
            List<Line> patternLines = allLines
                .Where(line => line.Layer != null && line.Layer.Name.Equals(PatternLayerName, StringComparison.OrdinalIgnoreCase))
                .ToList();
            Console.WriteLine($"'{PatternLayerName}' 레이어에 {patternLines.Count}개의 선분이 있습니다.");
            
            List<List<Line>> patternStairGroups = FindStairsByPattern(patternLines);
            Console.WriteLine($"패턴 기반으로 {patternStairGroups.Count}개의 계단 그룹을 발견했습니다.");
            
            // 양쪽 손잡이 타입 에스컬레이터 감지
            List<List<Line>> dualHandrailEscalators = FindEscalatorsByDualHandrails(filteredLinesByLayer);
            Console.WriteLine($"양쪽 손잡이 기반으로 {dualHandrailEscalators.Count}개의 에스컬레이터를 추가로 발견했습니다.");
            
            // 더 짧은 손잡이 타입 에스컬레이터 감지
            List<List<Line>> shorterHandrailEscalators = FindEscalatorsByShorterHandrails(filteredLinesByLayer);
            Console.WriteLine($"더 짧은 손잡이 기반으로 {shorterHandrailEscalators.Count}개의 에스컬레이터를 추가로 발견했습니다.");
            
            // 간소화된 에스컬레이터 (손잡이 + 3개 정도 계단) 감지
            List<List<Line>> simplifiedEscalators = FindSimplifiedEscalators(filteredLinesByLayer);
            Console.WriteLine($"간소화된 패턴으로 {simplifiedEscalators.Count}개의 에스컬레이터를 추가로 발견했습니다.");
            
            // 모든 계단 그룹을 합쳐서 클러스터링
            var allStairGroups = new List<List<Line>>(initialStairGroups);
            allStairGroups.AddRange(escalatorGroups);
            allStairGroups.AddRange(patternStairGroups);
            allStairGroups.AddRange(dualHandrailEscalators);
            allStairGroups.AddRange(shorterHandrailEscalators);
            allStairGroups.AddRange(simplifiedEscalators);
            
            stairSets = ClusterGroups(allStairGroups);
            Console.WriteLine($"전체 클러스터링 후, {stairSets.Count}개의 최종 계단/에스컬레이터 세트를 확인했습니다.");

            if (stairSets.Any())
            {
                Layer markLayer = new Layer("ENTRANCE_MARKS") { Color = AciColor.Red };
                doc.Layers.Add(markLayer);

                foreach (var stairSet in stairSets)
                {
                    List<Line> allLinesInSet = stairSet.SelectMany(g => g).ToList();
                    Vector3 entrancePoint = CalculateEntrancePoint(allLinesInSet);
                    doc.Entities.Add(new Circle(entrancePoint, 300) { Layer = markLayer, Thickness = 50 });
                }
                Console.WriteLine($"{stairSets.Count}개의 계단/에스컬레이터 세트에 최종 표시를 추가했습니다.");
            }
            else
            {
                Console.WriteLine("지정된 레이어에서 모든 조건을 만족하는 계단 세트를 찾지 못했습니다.");
            }
            
            doc.Save(outputFile);
            Console.WriteLine($"수정된 파일이 다음 경로에 저장되었습니다: {outputFile}");
        }
        catch (Exception ex)
        {
            Console.WriteLine($"오류가 발생했습니다: {ex.Message}");
        }
    }
    
    private static bool IsNeighbor(Line line1, Line line2)
    {
        if (!Vector2.AreParallel(new Vector2(line1.Direction.X, line1.Direction.Y), new Vector2(line2.Direction.X, line2.Direction.Y), ParallelAngleTolerance * Math.PI/180.0))
            return false;
        
        Vector2 mid1 = new Vector2((line1.StartPoint.X + line1.EndPoint.X) / 2.0, (line1.StartPoint.Y + line1.EndPoint.Y) / 2.0);
        Vector2 mid2 = new Vector2((line2.StartPoint.X + line2.EndPoint.X) / 2.0, (line2.StartPoint.Y + line2.EndPoint.Y) / 2.0);
        return Vector2.Distance(mid1, mid2) < NeighborDistanceThreshold;
    }

    private static bool HasBoundingLines(List<Line> group, List<Line> allLines)
    {
        if (group.Count < 2) return false;

        Vector2 stepDirection = new Vector2(group[0].Direction.X, group[0].Direction.Y);
        stepDirection.Normalize();
        Vector2 perpendicular = new Vector2(-stepDirection.Y, stepDirection.X);

        var allPoints = group.SelectMany(l => new[] { new Vector2(l.StartPoint.X, l.StartPoint.Y), new Vector2(l.EndPoint.X, l.EndPoint.Y) }).ToList();
        
        double minProjStep = allPoints.Min(p => (p.X * stepDirection.X) + (p.Y * stepDirection.Y));
        double maxProjStep = allPoints.Max(p => (p.X * stepDirection.X) + (p.Y * stepDirection.Y));
        double minProjPerp = allPoints.Min(p => (p.X * perpendicular.X) + (p.Y * perpendicular.Y));
        double maxProjPerp = allPoints.Max(p => (p.X * perpendicular.X) + (p.Y * perpendicular.Y));
        
        double groupWidth = maxProjStep - minProjStep;
        
        var searchBox1Min = minProjPerp - BoundingLineSearchMargin;
        var searchBox1Max = minProjPerp + BoundingLineSearchMargin;
        var searchBox2Min = maxProjPerp - BoundingLineSearchMargin;
        var searchBox2Max = maxProjPerp + BoundingLineSearchMargin;
        
        bool side1Found = false;
        bool side2Found = false;

        foreach (var line in allLines)
        {
            if(group.Contains(line)) continue;
            
            Vector2 currentLineDirection = new Vector2(line.Direction.X, line.Direction.Y);
            currentLineDirection.Normalize();
            double dotProduct = (currentLineDirection.X * stepDirection.X) + (currentLineDirection.Y * stepDirection.Y);
            
            if (Math.Abs(dotProduct) < Math.Sin(ParallelAngleTolerance * Math.PI / 180.0)) // Perpendicular check with tolerance
            {
                if (Vector3.Distance(line.StartPoint, line.EndPoint) < groupWidth * MinBoundingLineLengthRatio) continue;
                
                var lineMidPoint = new Vector2((line.StartPoint.X + line.EndPoint.X) / 2.0, (line.StartPoint.Y + line.EndPoint.Y) / 2.0);
                double lineProjPerp = (lineMidPoint.X * perpendicular.X) + (lineMidPoint.Y * perpendicular.Y);
                
                if (!side1Found && lineProjPerp > searchBox1Min && lineProjPerp < searchBox1Max) side1Found = true;
                if (!side2Found && lineProjPerp > searchBox2Min && lineProjPerp < searchBox2Max) side2Found = true;
                if (side1Found && side2Found) break;
            }
        }
        Console.WriteLine($"경계선 검사: {group.Count}개 라인, 측면1: {side1Found}, 측면2: {side2Found}");
        return side1Found || side2Found;
    }

    private static Vector3 CalculateEntrancePoint(List<Line> group)
    {
        if (!group.Any()) return Vector3.Zero;

        // 계단 그룹의 전체 중심점 계산
        Vector3 groupCenter = CalculateGroupCenter(group);
        
        // 계단 방향 벡터 계산 (정규화)
        Vector2 groupDir = new Vector2(group[0].Direction.X, group[0].Direction.Y);
        groupDir.Normalize();
        
        // 계단에 수직인 방향 (계단이 올라가는 방향)
        Vector2 perpendicular = new Vector2(-groupDir.Y, groupDir.X);
        
        // 각 계단을 수직 방향으로 투영하여 정렬 (가장 앞쪽/뒤쪽 찾기)
        var projectedLines = group.Select(line => new
        {
            Line = line,
            MidPoint = new Vector2(
                (line.StartPoint.X + line.EndPoint.X) / 2.0,
                (line.StartPoint.Y + line.EndPoint.Y) / 2.0
            ),
            Projection = ((line.StartPoint.X + line.EndPoint.X) / 2.0 * perpendicular.X) + 
                        ((line.StartPoint.Y + line.EndPoint.Y) / 2.0 * perpendicular.Y)
        }).OrderBy(x => x.Projection).ToList();
        
        // 가장 앞쪽에 있는 계단들 (입구 쪽)
        var entranceLines = projectedLines.Take(Math.Max(1, group.Count / 4)).ToList();
        
        // 입구 계단들의 중심점 계산
        double avgX = entranceLines.Average(x => x.MidPoint.X);
        double avgY = entranceLines.Average(x => x.MidPoint.Y);
        
        // 입구점을 계단 그룹 앞쪽으로 약간 이동 (500mm)
        Vector2 entranceOffset = perpendicular * -500.0; // 계단 앞쪽으로
        
        return new Vector3(
            avgX + entranceOffset.X,
            avgY + entranceOffset.Y,
            0);
    }
    
    private static List<List<List<Line>>> ClusterGroups(List<List<Line>> initialGroups)
    {
        List<List<List<Line>>> sets = new List<List<List<Line>>>();
        if (!initialGroups.Any()) return sets;
        
        HashSet<int> clusteredGroupIndices = new HashSet<int>();
        for (int i = 0; i < initialGroups.Count; i++)
        {
            if (clusteredGroupIndices.Contains(i)) continue;
            List<List<Line>> newSet = new List<List<Line>> { initialGroups[i] };
            clusteredGroupIndices.Add(i);
            for (int j = i + 1; j < initialGroups.Count; j++)
            {
                if (clusteredGroupIndices.Contains(j)) continue;
                Vector3 center1 = CalculateGroupCenter(newSet.SelectMany(g => g).ToList());
                Vector3 center2 = CalculateGroupCenter(initialGroups[j]);
                if (Vector3.Distance(center1, center2) < ClusterDistanceThreshold)
                {
                    newSet.Add(initialGroups[j]);
                    clusteredGroupIndices.Add(j);
                }
            }
            sets.Add(newSet);
        }
        return sets;
    }

    private static Vector3 CalculateGroupCenter(List<Line> group)
    {
        if (!group.Any()) return Vector3.Zero;
        double totalX = 0, totalY = 0;
        foreach (var line in group)
        {
            totalX += line.StartPoint.X + line.EndPoint.X;
            totalY += line.StartPoint.Y + line.EndPoint.Y;
        }
        int pointCount = group.Count * 2;
        return new Vector3(totalX / pointCount, totalY / pointCount, 0);
    }
    
    private static List<List<Line>> FindEscalatorsByHandrail(List<Line> allLines)
    {
        List<List<Line>> escalatorGroups = new List<List<Line>>();
        
        // 1. 에스컬레이터 손잡이 길이에 해당하는 선분들을 찾기
        var potentialHandrails = allLines.Where(line => 
            Math.Abs(Vector3.Distance(line.StartPoint, line.EndPoint) - EscalatorHandrailLength) < HandrailLengthTolerance
        ).ToList();
        
        Console.WriteLine($"길이 {EscalatorHandrailLength}±{HandrailLengthTolerance}에 해당하는 손잡이 후보: {potentialHandrails.Count}개");
        
        foreach (var handrail in potentialHandrails)
        {
            // 2. 각 손잡이에 대해 수직인 짧은 선분들 찾기
            List<Line> steps = FindPerpendicularSteps(handrail, allLines);
            
            if (steps.Count >= MinLinesInStairGroup)
            {
                Console.WriteLine($"손잡이 기반 에스컬레이터: {steps.Count}개 계단 발견");
                escalatorGroups.Add(steps);
            }
        }
        
        return escalatorGroups;
    }
    
    private static List<Line> FindPerpendicularSteps(Line handrail, List<Line> allLines)
    {
        List<Line> steps = new List<Line>();
        
        Vector2 handrailDirection = new Vector2(handrail.Direction.X, handrail.Direction.Y);
        handrailDirection.Normalize();
        
        // 손잡이 주변 영역에서 수직인 선분들 찾기
        double searchDistance = 3000.0; // 손잡이 주변 3m 반경에서 검색
        
        Vector2 handrailMid = new Vector2(
            (handrail.StartPoint.X + handrail.EndPoint.X) / 2.0,
            (handrail.StartPoint.Y + handrail.EndPoint.Y) / 2.0
        );
        
        foreach (var line in allLines)
        {
            if (line == handrail) continue;
            
            Vector2 lineMid = new Vector2(
                (line.StartPoint.X + line.EndPoint.X) / 2.0,
                (line.StartPoint.Y + line.EndPoint.Y) / 2.0
            );
            
            // 손잡이 근처에 있는지 확인
            if (Vector2.Distance(handrailMid, lineMid) > searchDistance) continue;
            
            Vector2 lineDirection = new Vector2(line.Direction.X, line.Direction.Y);
            lineDirection.Normalize();
            
            // 수직인지 확인 (내적이 0에 가까운지)
            double dotProduct = Math.Abs((handrailDirection.X * lineDirection.X) + (handrailDirection.Y * lineDirection.Y));
            double perpendicularThreshold = Math.Sin(HandrailPerpendicularTolerance * Math.PI / 180.0);
            
            if (dotProduct < perpendicularThreshold)
            {
                steps.Add(line);
            }
        }
        
        return steps;
    }
    
    private static List<List<Line>> FindStairsByPattern(List<Line> patternLines)
    {
        List<List<Line>> stairGroups = new List<List<Line>>();
        if (!patternLines.Any()) return stairGroups;
        
        HashSet<Line> visitedLines = new HashSet<Line>();
        
        foreach (var line in patternLines)
        {
            if (visitedLines.Contains(line)) continue;
            
            List<Line> currentGroup = new List<Line>();
            Queue<Line> queue = new Queue<Line>();
            queue.Enqueue(line);
            visitedLines.Add(line);
            
            while (queue.Count > 0)
            {
                Line currentLine = queue.Dequeue();
                currentGroup.Add(currentLine);
                
                foreach (var potentialNeighbor in patternLines)
                {
                    if (visitedLines.Contains(potentialNeighbor)) continue;
                    
                    // 패턴 레이어의 선분들이 근처에 있고 평행한지 확인
                    if (IsPatternNeighbor(currentLine, potentialNeighbor))
                    {
                        visitedLines.Add(potentialNeighbor);
                        queue.Enqueue(potentialNeighbor);
                    }
                }
            }
            
            // 최소 개수 이상의 평행한 선분이 있으면 계단으로 간주
            if (currentGroup.Count >= MinLinesInStairGroup)
            {
                Console.WriteLine($"패턴 레이어에서 {currentGroup.Count}개 선분으로 구성된 계단 그룹 발견");
                stairGroups.Add(currentGroup);
            }
        }
        
        return stairGroups;
    }
    
    private static bool IsPatternNeighbor(Line line1, Line line2)
    {
        // 평행 여부 확인 (기존과 동일한 로직)
        if (!Vector2.AreParallel(new Vector2(line1.Direction.X, line1.Direction.Y), 
                                new Vector2(line2.Direction.X, line2.Direction.Y), 
                                ParallelAngleTolerance * Math.PI/180.0))
            return false;
        
        // 거리 확인 (패턴 선분들은 더 가까울 수 있음)
        Vector2 mid1 = new Vector2((line1.StartPoint.X + line1.EndPoint.X) / 2.0, 
                                  (line1.StartPoint.Y + line1.EndPoint.Y) / 2.0);
        Vector2 mid2 = new Vector2((line2.StartPoint.X + line2.EndPoint.X) / 2.0, 
                                  (line2.StartPoint.Y + line2.EndPoint.Y) / 2.0);
        
        // 패턴 선분용 더 작은 거리 임계값 사용
        return Vector2.Distance(mid1, mid2) < NeighborDistanceThreshold * 2.0;
    }
    
    private static List<List<Line>> FindEscalatorsByDualHandrails(List<Line> allLines)
    {
        List<List<Line>> escalatorGroups = new List<List<Line>>();
        
        // 1. 긴 선분들을 찾기 (잠재적 손잡이)
        var potentialHandrails = allLines.Where(line => 
            Vector3.Distance(line.StartPoint, line.EndPoint) >= MinHandrailLength
        ).ToList();
        
        Console.WriteLine($"길이 {MinHandrailLength}mm 이상의 잠재적 손잡이: {potentialHandrails.Count}개");
        
        HashSet<Line> usedHandrails = new HashSet<Line>();
        
        // 2. 손잡이 쌍을 찾기 (중복 방지)
        for (int i = 0; i < potentialHandrails.Count; i++)
        {
            if (usedHandrails.Contains(potentialHandrails[i])) continue;
            
            for (int j = i + 1; j < potentialHandrails.Count; j++)
            {
                if (usedHandrails.Contains(potentialHandrails[j])) continue;
                
                var handrail1 = potentialHandrails[i];
                var handrail2 = potentialHandrails[j];
                
                // 두 손잡이가 평행하고 적당한 거리에 있는지 확인
                if (AreTwoHandRailsParallel(handrail1, handrail2))
                {
                    // 두 손잡이 사이의 계단들 찾기
                    List<Line> stepsBetween = FindStepsBetweenHandrails(handrail1, handrail2, allLines);
                    
                    if (stepsBetween.Count >= MinLinesInStairGroup)
                    {
                        Console.WriteLine($"양쪽 손잡이 사이에서 {stepsBetween.Count}개 계단으로 구성된 에스컬레이터 발견");
                        escalatorGroups.Add(stepsBetween);
                        
                        // 사용된 손잡이 마킹
                        usedHandrails.Add(handrail1);
                        usedHandrails.Add(handrail2);
                        
                        break; // 이 손잡이는 더 이상 다른 쌍으로 사용하지 않음
                    }
                }
            }
        }
        
        return escalatorGroups;
    }
    
    private static bool AreTwoHandRailsParallel(Line handrail1, Line handrail2)
    {
        // 평행 여부 확인
        Vector2 dir1 = new Vector2(handrail1.Direction.X, handrail1.Direction.Y);
        Vector2 dir2 = new Vector2(handrail2.Direction.X, handrail2.Direction.Y);
        dir1.Normalize();
        dir2.Normalize();
        
        if (!Vector2.AreParallel(dir1, dir2, ParallelAngleTolerance * Math.PI / 180.0))
            return false;
        
        // 거리 확인
        Vector2 mid1 = new Vector2(
            (handrail1.StartPoint.X + handrail1.EndPoint.X) / 2.0,
            (handrail1.StartPoint.Y + handrail1.EndPoint.Y) / 2.0
        );
        Vector2 mid2 = new Vector2(
            (handrail2.StartPoint.X + handrail2.EndPoint.X) / 2.0,
            (handrail2.StartPoint.Y + handrail2.EndPoint.Y) / 2.0
        );
        
        double distance = Vector2.Distance(mid1, mid2);
        return distance >= MinHandrailDistance && distance <= MaxHandrailDistance;
    }
    
    private static List<Line> FindStepsBetweenHandrails(Line handrail1, Line handrail2, List<Line> allLines)
    {
        List<Line> steps = new List<Line>();
        
        // 두 손잡이의 중점들
        Vector2 mid1 = new Vector2(
            (handrail1.StartPoint.X + handrail1.EndPoint.X) / 2.0,
            (handrail1.StartPoint.Y + handrail1.EndPoint.Y) / 2.0
        );
        Vector2 mid2 = new Vector2(
            (handrail2.StartPoint.X + handrail2.EndPoint.X) / 2.0,
            (handrail2.StartPoint.Y + handrail2.EndPoint.Y) / 2.0
        );
        
        // 손잡이 방향
        Vector2 handrailDir = new Vector2(handrail1.Direction.X, handrail1.Direction.Y);
        handrailDir.Normalize();
        
        foreach (var line in allLines)
        {
            if (line == handrail1 || line == handrail2) continue;
            
            Vector2 lineMid = new Vector2(
                (line.StartPoint.X + line.EndPoint.X) / 2.0,
                (line.StartPoint.Y + line.EndPoint.Y) / 2.0
            );
            
            // 선분이 두 손잡이 사이에 있는지 확인
            if (IsPointBetweenHandrails(lineMid, mid1, mid2))
            {
                // 손잡이와 평행한지 확인
                Vector2 lineDir = new Vector2(line.Direction.X, line.Direction.Y);
                lineDir.Normalize();
                
                if (Vector2.AreParallel(handrailDir, lineDir, ParallelAngleTolerance * Math.PI / 180.0))
                {
                    steps.Add(line);
                }
            }
        }
        
        return steps;
    }
    
    private static bool IsPointBetweenHandrails(Vector2 point, Vector2 handrail1Mid, Vector2 handrail2Mid)
    {
        // 점이 두 손잡이를 잇는 선분 근처에 있는지 확인
        Vector2 handrailVector = handrail2Mid - handrail1Mid;
        Vector2 pointVector = point - handrail1Mid;
        
        // 투영 계산
        double projection = (pointVector.X * handrailVector.X + pointVector.Y * handrailVector.Y) / 
                           (handrailVector.X * handrailVector.X + handrailVector.Y * handrailVector.Y);
        
        // 점이 두 손잡이 사이에 있는지 (0 <= projection <= 1)
        if (projection < 0 || projection > 1) return false;
        
        // 두 손잡이를 잇는 선에서의 거리가 적당한지 확인
        Vector2 projectedPoint = handrail1Mid + handrailVector * projection;
        double distanceToLine = Vector2.Distance(point, projectedPoint);
        
        return distanceToLine < MaxHandrailDistance; // 여유롭게 설정
    }
    
    private static List<List<Line>> FindEscalatorsByShorterHandrails(List<Line> allLines)
    {
        List<List<Line>> escalatorGroups = new List<List<Line>>();
        
        // 더 짧은 손잡이 후보 찾기 (2m 이상, 3m 미만)
        var shorterHandrails = allLines.Where(line => 
        {
            double length = Vector3.Distance(line.StartPoint, line.EndPoint);
            return length >= ShorterHandrailLength && length < MinHandrailLength;
        }).ToList();
        
        Console.WriteLine($"길이 {ShorterHandrailLength}-{MinHandrailLength}mm 범위의 짧은 손잡이 후보: {shorterHandrails.Count}개");
        
        HashSet<Line> usedHandrails = new HashSet<Line>();
        
        // 짧은 손잡이 쌍을 찾기
        for (int i = 0; i < shorterHandrails.Count; i++)
        {
            if (usedHandrails.Contains(shorterHandrails[i])) continue;
            
            for (int j = i + 1; j < shorterHandrails.Count; j++)
            {
                if (usedHandrails.Contains(shorterHandrails[j])) continue;
                
                var handrail1 = shorterHandrails[i];
                var handrail2 = shorterHandrails[j];
                
                // 두 손잡이가 평행하고 적당한 거리에 있는지 확인 (더 작은 거리 허용)
                if (AreShorterHandrailsParallel(handrail1, handrail2))
                {
                    List<Line> stepsBetween = FindStepsBetweenHandrails(handrail1, handrail2, allLines);
                    
                    if (stepsBetween.Count >= MinLinesInStairGroup)
                    {
                        Console.WriteLine($"짧은 손잡이 사이에서 {stepsBetween.Count}개 계단으로 구성된 에스컬레이터 발견");
                        escalatorGroups.Add(stepsBetween);
                        
                        usedHandrails.Add(handrail1);
                        usedHandrails.Add(handrail2);
                        break;
                    }
                }
            }
        }
        
        return escalatorGroups;
    }
    
    private static bool AreShorterHandrailsParallel(Line handrail1, Line handrail2)
    {
        // 평행 여부 확인 (기존과 동일)
        Vector2 dir1 = new Vector2(handrail1.Direction.X, handrail1.Direction.Y);
        Vector2 dir2 = new Vector2(handrail2.Direction.X, handrail2.Direction.Y);
        dir1.Normalize();
        dir2.Normalize();
        
        if (!Vector2.AreParallel(dir1, dir2, ParallelAngleTolerance * Math.PI / 180.0))
            return false;
        
        // 더 작은 거리 허용
        Vector2 mid1 = new Vector2(
            (handrail1.StartPoint.X + handrail1.EndPoint.X) / 2.0,
            (handrail1.StartPoint.Y + handrail1.EndPoint.Y) / 2.0
        );
        Vector2 mid2 = new Vector2(
            (handrail2.StartPoint.X + handrail2.EndPoint.X) / 2.0,
            (handrail2.StartPoint.Y + handrail2.EndPoint.Y) / 2.0
        );
        
        double distance = Vector2.Distance(mid1, mid2);
        return distance >= MinHandrailDistance * 0.7 && distance <= MaxHandrailDistance * 0.8; // 더 작은 범위
    }
    
    private static List<List<Line>> FindSimplifiedEscalators(List<Line> allLines)
    {
        List<List<Line>> escalatorGroups = new List<List<Line>>();
        
        // 긴 손잡이 찾기 (기존 로직과 동일하지만 더 넓은 범위)
        var longHandrails = allLines.Where(line => 
            Vector3.Distance(line.StartPoint, line.EndPoint) >= ShorterHandrailLength
        ).ToList();
        
        Console.WriteLine($"간소화된 에스컬레이터용 긴 손잡이 후보: {longHandrails.Count}개");
        
        HashSet<Line> usedHandrails = new HashSet<Line>();
        
        foreach (var handrail in longHandrails)
        {
            if (usedHandrails.Contains(handrail)) continue;
            
            // 손잡이 근처의 평행 선분들 찾기
            List<Line> nearbyParallelLines = FindNearbyParallelLines(handrail, allLines);
            
            // 간소화된 에스컬레이터 조건: 3-5개 계단
            if (nearbyParallelLines.Count >= MinStepsForSimplifiedEscalator && 
                nearbyParallelLines.Count <= MaxStepsForSimplifiedEscalator)
            {
                Console.WriteLine($"간소화된 에스컬레이터: 손잡이 근처 {nearbyParallelLines.Count}개 계단 발견");
                escalatorGroups.Add(nearbyParallelLines);
                usedHandrails.Add(handrail);
            }
        }
        
        return escalatorGroups;
    }
    
    private static List<Line> FindNearbyParallelLines(Line handrail, List<Line> allLines)
    {
        List<Line> parallelLines = new List<Line>();
        
        Vector2 handrailDir = new Vector2(handrail.Direction.X, handrail.Direction.Y);
        handrailDir.Normalize();
        
        Vector2 handrailMid = new Vector2(
            (handrail.StartPoint.X + handrail.EndPoint.X) / 2.0,
            (handrail.StartPoint.Y + handrail.EndPoint.Y) / 2.0
        );
        
        double searchRadius = 1500.0; // 손잡이 근처 1.5m 반경에서 검색
        
        foreach (var line in allLines)
        {
            if (line == handrail) continue;
            
            Vector2 lineMid = new Vector2(
                (line.StartPoint.X + line.EndPoint.X) / 2.0,
                (line.StartPoint.Y + line.EndPoint.Y) / 2.0
            );
            
            // 손잡이 근처에 있는지 확인
            if (Vector2.Distance(handrailMid, lineMid) > searchRadius) continue;
            
            // 평행한지 확인
            Vector2 lineDir = new Vector2(line.Direction.X, line.Direction.Y);
            lineDir.Normalize();
            
            if (Vector2.AreParallel(handrailDir, lineDir, ParallelAngleTolerance * Math.PI / 180.0))
            {
                parallelLines.Add(line);
            }
        }
        
        return parallelLines;
    }
}