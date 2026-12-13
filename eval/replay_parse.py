"""해석 평가 재생 (회귀 테스트, API 호출 없음)

eval/results/parse_<model>.csv 에 기록된 LLM 출력을 지금의 정지 키워드 검사와 C++ 검증기(validate_cli)에
다시 넣어, 기록된 최종 판정과 같은지 확인한다. places.yaml 이나 검증 규칙을 바꿨을 때 LLM 을 다시 부르지 않고도
판정이 달라졌는지 바로 알 수 있다. CI 에서 돈다.

  python3 eval/replay_parse.py [--validate <validate_cli 경로>]
  종료 코드: 0 = 전부 같음, 1 = 달라진 판정이 있음
"""
import argparse
import csv
import glob
import os
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "langnav_py"))
from langnav_py.parser import is_stop, load_catalog  # noqa: E402

WS = os.path.abspath(os.path.join(HERE, "..", "..", ".."))


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--places", default=os.path.join(HERE, "..", "langnav_bringup", "config", "places.yaml"))
    ap.add_argument("--validate", default=os.path.join(WS, "install", "langnav_cpp", "lib", "langnav_cpp", "validate_cli"))
    a = ap.parse_args()

    catalog = load_catalog(a.places)
    files = sorted(glob.glob(os.path.join(HERE, "results", "parse_*.csv")))
    if not files:
        sys.exit("기록된 해석 결과(eval/results/parse_*.csv)가 없음")

    changed = 0
    total = 0
    for path in files:
        rows = list(csv.DictReader(open(path, encoding="utf8")))
        val = subprocess.Popen([a.validate, a.places], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
        for r in rows:
            if is_stop(r["text"], catalog):
                got = "stop"
            elif r["llm_output"] == "(정지 키워드)":
                got = "(정지 키워드가 더 이상 안 잡힘)"
            else:
                val.stdin.write(r["llm_output"].replace("\n", " ") + "\n")
                val.stdin.flush()
                res = val.stdout.readline().rstrip("\n").split("\t")
                got = f"go:{res[1]}" if res[0] == "go" else res[0]
            total += 1
            if got != r["decision"]:
                changed += 1
                print(f"✗ {os.path.basename(path)}: \"{r['text']}\" 기록 {r['decision']} → 지금 {got}")
        val.stdin.close()
        val.wait()

    print(f"{total}개 중 판정이 달라진 것 {changed}개")
    sys.exit(1 if changed else 0)


if __name__ == "__main__":
    main()
