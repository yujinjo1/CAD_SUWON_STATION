# -*- coding: utf-8 -*-
# 두 개의 TXT 파일을 중복 제거하면서 합치기
import os

def merge_txt_files(file1, file2, output_file):
    """두 TXT 파일을 섹션별로 중복 제거하면서 합치기"""

    def parse_file(filepath):
        """파일을 섹션별로 파싱"""
        sections = {
            "LINES": set(),
            "POLYLINES": set(),
            "STAIRS": set(),
            "ELEVATORS": set(),
            "ESCALATORS": set(),
            "DOORS": set()
        }

        current_section = None

        with open(filepath, 'r', encoding='utf-8') as f:
            for line in f:
                line = line.strip()
                if not line:
                    continue

                # 섹션 헤더 확인
                if line in sections.keys():
                    current_section = line
                elif current_section:
                    sections[current_section].add(line)

        return sections

    print(f"[읽기] {os.path.basename(file1)}")
    sections1 = parse_file(file1)

    print(f"[읽기] {os.path.basename(file2)}")
    sections2 = parse_file(file2)

    # 섹션별로 합치기 (중복 자동 제거)
    merged_sections = {}
    for section in sections1.keys():
        merged_sections[section] = sections1[section].union(sections2[section])
        count1 = len(sections1[section])
        count2 = len(sections2[section])
        merged_count = len(merged_sections[section])
        duplicates = count1 + count2 - merged_count
        print(f"[{section}] 파일1: {count1}개, 파일2: {count2}개, 합계: {merged_count}개 (중복 제거: {duplicates}개)")

    # 결과 파일 저장
    with open(output_file, 'w', encoding='utf-8') as f:
        for section in ["LINES", "POLYLINES", "STAIRS", "ELEVATORS", "ESCALATORS", "DOORS"]:
            f.write(section + "\n")
            for item in sorted(merged_sections[section]):
                f.write(item + "\n")

    print(f"\n[저장 완료] {os.path.basename(output_file)}")
    print(f"위치: {output_file}")

if __name__ == "__main__":
    # 합칠 파일 쌍들
    file_pairs = [
        (r"C:\Users\yujinjo\cad\FINAL\B2F_ele_.txt",
         r"C:\Users\yujinjo\cad\FINAL\B2F_ES.txt",
         r"C:\Users\yujinjo\cad\FINAL\B2F_merged.txt"),
        (r"C:\Users\yujinjo\cad\FINAL\B3F_ele_.txt",
         r"C:\Users\yujinjo\cad\FINAL\B3F_ES.txt",
         r"C:\Users\yujinjo\cad\FINAL\B3F_merged.txt"),
        (r"C:\Users\yujinjo\cad\FINAL\B4F_ele_.txt",
         r"C:\Users\yujinjo\cad\FINAL\B4F_ES.txt",
         r"C:\Users\yujinjo\cad\FINAL\B4F_merged.txt")
    ]

    for file1, file2, output_file in file_pairs:
        print(f"\n{'='*60}")
        merge_txt_files(file1, file2, output_file)
        print(f"{'='*60}")
