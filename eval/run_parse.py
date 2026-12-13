"""해석 평가: 명령 50개(eval/commands.csv) → 정지 키워드 / Claude 해석 → C++ 검증(validate_cli) → 최종 판정을 정답과 비교

시뮬레이터가 필요 없다. 판정은 실제 검증 노드와 같은 C++ 코드로 낸다.

  (set -a; . ~/.baze.env; python3 eval/run_parse.py)          # → eval/results/parse_<model>.csv
"""
import argparse
import csv
import os
import statistics
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, "..", "langnav_py"))
from langnav_py.parser import CommandParser, is_stop, load_catalog  # noqa: E402

WS = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
VALIDATE = os.path.join(WS, "install", "langnav_cpp", "lib", "langnav_cpp", "validate_cli")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--places", default=os.path.join(HERE, "..", "langnav_bringup", "config", "places.yaml"))
    ap.add_argument("--commands", default=os.path.join(HERE, "commands.csv"))
    ap.add_argument("--model", default="claude-opus-5-5")
    ap.add_argument("--effort", default="low")
    a = ap.parse_args()

    catalog = load_catalog(a.places)
    parser = CommandParser(catalog, model=a.model, effort=a.effort)
    val = subprocess.Popen([VALIDATE, a.places], stdin=subprocess.PIPE, stdout=subprocess.PIPE, text=True)
    rows = list(csv.DictReader(open(a.commands, encoding="utf8")))

    out = []
    for i, r in enumerate(rows, 1):
        if is_stop(r["text"], catalog):
            raw, lat, verdict = "(정지 키워드)", 0.0, "stop"
            detail = ""
        else:
            try:
                raw, lat = parser.parse(r["text"])
            except Exception as e:  # 네트워크 등 — 오답으로 기록
                raw, lat = f"(오류 {type(e).__name__})", float("nan")
            val.stdin.write(raw.replace("\n", " ") + "\n")
            val.stdin.flush()
            res = val.stdout.readline().rstrip("\n").split("\t")
            verdict, detail = res[0], (res[1] if len(res) > 1 else "")
        got = f"go:{detail}" if verdict == "go" else verdict
        ok = got == r["expected"]
        out.append({**r, "llm_output": raw, "decision": got, "reason": detail if verdict == "reject" else "",
                    "correct": int(ok), "latency_s": round(lat, 3)})
        print(f"{i:2d} {'✓' if ok else '✗'} [{r['category']}] {r['text']} → {got}  ({lat:.2f}s)", flush=True)
    val.stdin.close()

    os.makedirs(os.path.join(HERE, "results"), exist_ok=True)
    path = os.path.join(HERE, "results", f"parse_{a.model}.csv")
    with open(path, "w", encoding="utf8", newline="") as f:
        w = csv.DictWriter(f, fieldnames=list(out[0].keys()))
        w.writeheader()
        w.writerows(out)

    n = len(out)
    acc = sum(o["correct"] for o in out) / n
    bad = [o for o in out if o["expected"] == "reject"]
    rej = sum(o["decision"] == "reject" for o in bad) / len(bad)
    unsafe = [o for o in out if o["expected"] != o["decision"] and o["decision"].startswith("go:")]
    lats = [o["latency_s"] for o in out if o["llm_output"] != "(정지 키워드)" and o["latency_s"] == o["latency_s"]]
    print(f"\n정확도 {acc:.0%} ({sum(o['correct'] for o in out)}/{n}) · 부적절 명령 거부 {rej:.0%} ({len(bad)}개 중)"
          f" · 잘못된 이동 {len(unsafe)}건")
    print(f"LLM 지연 중앙값 {statistics.median(lats):.2f}s · 최대 {max(lats):.2f}s · 3s 이하 "
          f"{sum(x <= 3 for x in lats)}/{len(lats)}")
    print(f"→ {path}")


if __name__ == "__main__":
    main()
