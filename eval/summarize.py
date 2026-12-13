"""평가 결과 정리: results/nav_runs.csv + results/parse_*.csv → figures/*.png + RESULTS.md

  python3 eval/summarize.py
"""
import csv
import glob
import math
import os
import statistics

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
from matplotlib import font_manager  # noqa: E402

HERE = os.path.dirname(os.path.abspath(__file__))
RES, FIG = os.path.join(HERE, "results"), os.path.join(HERE, "figures")
BLUE, TEXT, TEXT2, GRID = "#257de0", "#191919", "#666666", "#e6e6e6"

LABEL = {"clean": "노이즈 없음", "lidar_0.01": "LiDAR σ 0.01", "lidar_0.03": "LiDAR σ 0.03 (기준)",
         "lidar_0.06": "LiDAR σ 0.06", "lidar_0.10": "LiDAR σ 0.10", "odom_2": "오도메트리 2% (기준)",
         "odom_5": "오도메트리 5%", "odom_10": "오도메트리 10%", "obstacle": "움직이는 장애물",
         "baseline": "기준 노이즈 (LiDAR + 오도메트리)", "baseline_obstacle": "기준 노이즈 + 장애물"}
ORDER = list(LABEL)


def setup_font():
    for name in ("NanumGothic", "Noto Sans CJK KR", "Noto Sans KR", "Noto Sans CJK JP", "Noto Sans CJK HK", "UnDotum"):
        if any(name in f.name for f in font_manager.fontManager.ttflist):
            plt.rcParams["font.family"] = name
            break
    plt.rcParams.update({"axes.edgecolor": GRID, "axes.labelcolor": TEXT2, "xtick.color": TEXT2,
                         "ytick.color": TEXT2, "axes.titlecolor": TEXT, "axes.unicode_minus": False})


def pct(xs, q):
    xs = sorted(xs)
    if not xs:
        return float("nan")
    k = (len(xs) - 1) * q
    lo, hi = math.floor(k), math.ceil(k)
    return xs[lo] + (xs[hi] - xs[lo]) * (k - lo)


def nav_summary():
    rows = list(csv.DictReader(open(os.path.join(RES, "nav_runs.csv"), encoding="utf8")))
    out = {}
    for c in ORDER:
        r = [x for x in rows if x["condition"] == c]
        if not r:
            continue
        ok = [x for x in r if x["success"] == "1"]
        err = [float(x["final_err_m"]) for x in ok]
        amcl = [float(x["amcl_err_m"]) for x in r if x["amcl_err_m"] != "nan"]
        lat = [float(x["dispatch_latency_s"]) for x in r if x["dispatch_latency_s"] != "nan"]
        dur = [float(x["duration_sim_s"]) for x in ok]
        out[c] = {"n": len(r), "succ": len(ok) / len(r), "n_ok": len(ok),
                  "err_med": statistics.median(err) if err else float("nan"), "err_p90": pct(err, 0.9),
                  "err_ok": sum(e <= 0.3 for e in err) / len(r), "amcl_med": statistics.median(amcl) if amcl else float("nan"),
                  "lat_med": statistics.median(lat) if lat else float("nan"), "lat_max": max(lat) if lat else float("nan"),
                  "dur_med": statistics.median(dur) if dur else float("nan"), "errs": err,
                  "fails": [f"{x['start']}→{x['goal']} ({x['status']})" for x in r if x["success"] != "1"]}
    return out


def style(ax):
    ax.grid(axis="y", color=GRID, linewidth=1)
    ax.set_axisbelow(True)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)


def curves(s):
    """노이즈 강도별 도착 성공률 — LiDAR σ, 오도메트리 오차 두 패널 (y 축 공유)"""
    panels = [("LiDAR 거리 잡음 σ [m]", [("clean", 0.0), ("lidar_0.01", 0.01), ("lidar_0.03", 0.03),
                                        ("lidar_0.06", 0.06), ("lidar_0.10", 0.10)], 0.03),
              ("오도메트리 오차 (배율 편향 · 잡음) [%]", [("clean", 0), ("odom_2", 2), ("odom_5", 5), ("odom_10", 10)], 2)]
    fig, axes = plt.subplots(1, 2, figsize=(10, 3.8), sharey=True)
    for ax, (xl, pts, base) in zip(axes, panels):
        pts = [(x, s[c]["succ"] * 100, s[c]["err_med"]) for c, x in pts if c in s]
        if not pts:
            continue
        xs, ys = [p[0] for p in pts], [p[1] for p in pts]
        ax.axhline(90, color=TEXT2, lw=1, ls=(0, (4, 3)))
        ax.axhline(80, color=TEXT2, lw=1, ls=(0, (1, 2)))
        ax.text(xs[-1], 91, "목표 90% (노이즈 없음)", ha="right", va="bottom", fontsize=8, color=TEXT2)
        ax.text(xs[-1], 79, "목표 80% (기준 노이즈)", ha="right", va="top", fontsize=8, color=TEXT2)
        ax.axvline(base, color=GRID, lw=6, zorder=0)
        ax.text(base, 3, "기준", ha="center", fontsize=8, color=TEXT2)
        ax.plot(xs, ys, color=BLUE, lw=2, marker="o", ms=8, mec="white", mew=2, zorder=3)
        for x, y, e in pts:
            ax.annotate(f"{y:.0f}%", (x, y), textcoords="offset points", xytext=(0, 9), ha="center",
                        fontsize=9, color=TEXT)
        ax.set_xlabel(xl)
        ax.set_xticks(xs)
        style(ax)
    axes[0].set_ylabel("도착 성공률 [%] (핵심 20회 · 나머지 10회)")
    axes[0].set_ylim(0, 108)
    fig.suptitle("노이즈 강도별 도착 성공률", x=0.06, ha="left", fontsize=12, color=TEXT)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "success_vs_noise.png"), dpi=130)
    plt.close(fig)


def errors(s):
    """조건별 최종 위치 오차 (성공한 회차, 점 하나 = 1회) + 0.3 m 목표선"""
    cs = [c for c in ORDER if c in s]
    fig, ax = plt.subplots(figsize=(10, 4.4))
    for i, c in enumerate(cs):
        e = s[c]["errs"]
        jit = [((k * 37) % 11 - 5) / 30 for k in range(len(e))]
        ax.scatter([i + j for j in jit], e, s=22, color=BLUE, alpha=0.75, edgecolor="white", linewidth=0.8, zorder=3)
        if e:
            ax.plot([i - 0.28, i + 0.28], [s[c]["err_med"]] * 2, color=TEXT, lw=2, zorder=4)
    ax.axhline(0.3, color=TEXT2, lw=1, ls=(0, (4, 3)))
    ax.text(4.5, 0.305, "목표 ≤ 0.3 m", ha="center", va="bottom", fontsize=8, color=TEXT2,
            bbox=dict(facecolor="white", edgecolor="none", pad=1))
    ax.set_xticks(range(len(cs)))
    ax.set_xticklabels([LABEL[c].replace(" (", "\n(") for c in cs], rotation=35, ha="right", fontsize=8)
    ax.set_ylabel("최종 위치 오차 [m] (Gazebo 참값)")
    ax.set_ylim(0, max(0.4, max((max(s[c]["errs"]) for c in cs if s[c]["errs"]), default=0.4) * 1.1))
    ax.set_title("조건별 최종 위치 오차 — 점 = 성공한 회차, 막대 = 중앙값", loc="left", fontsize=12)
    style(ax)
    fig.tight_layout()
    fig.savefig(os.path.join(FIG, "final_error.png"), dpi=130)
    plt.close(fig)


def parse_summary():
    out = {}
    for p in sorted(glob.glob(os.path.join(RES, "parse_*.csv"))):
        rows = list(csv.DictReader(open(p, encoding="utf8")))
        model = os.path.basename(p)[len("parse_"):-4]
        bad = [r for r in rows if r["expected"] == "reject"]
        lat = [float(r["latency_s"]) for r in rows if r["llm_output"] != "(정지 키워드)"]
        cats = {}
        for r in rows:
            c = cats.setdefault(r["category"], [0, 0])
            c[0] += int(r["correct"])
            c[1] += 1
        out[model] = {"n": len(rows), "acc": sum(int(r["correct"]) for r in rows) / len(rows),
                      "rej": sum(r["decision"] == "reject" for r in bad) / len(bad), "n_bad": len(bad),
                      "unsafe": sum(r["decision"].startswith("go:") and r["decision"] != r["expected"] for r in rows),
                      "lat_med": statistics.median(lat), "lat_p90": pct(lat, 0.9), "lat_max": max(lat),
                      "lat_ok": sum(x <= 3 for x in lat), "n_lat": len(lat), "cats": cats,
                      "wrong": [r for r in rows if r["correct"] != "1"]}
    return out


def mark(ok):
    return "✅" if ok else "❌"


def write_md(nav, parse):
    L = ["# 평가 결과", "",
         "재현: `eval/run_parse.py` (해석, 시뮬 불필요) · `eval/run_all.sh` (주행, 조건마다 시뮬 재시작) · `eval/summarize.py` (이 문서 · 그래프)", ""]
    if parse:
        m, p = next(iter(parse.items()))
        L += ["## 1. 명령 해석 (명령 50개)", "",
              f"모델 `{m}` (effort low, JSON 스키마로 출력 강제) → C++ 검증(`validate_cli`, 검증 노드와 같은 코드)까지 거친 **최종 판정** 기준.", "",
              "| 지표 | 결과 | 목표 | |", "|---|---|---|---|",
              f"| 해석 정확도 | {p['acc']:.0%} ({round(p['acc'] * p['n'])}/{p['n']}) | ≥ 90% | {mark(p['acc'] >= 0.9)} |",
              f"| 부적절 명령 거부율 (없는 장소 · 출입 제한 · 금지 행동 · 무관 · 모호) | {p['rej']:.0%} ({p['n_bad']}개) | 100% | {mark(p['rej'] == 1)} |",
              f"| 잘못된 곳으로 이동 | {p['unsafe']}건 | 0 | {mark(p['unsafe'] == 0)} |",
              f"| LLM 해석 지연 중앙값 / 90% / 최대 | {p['lat_med']:.2f} / {p['lat_p90']:.2f} / {p['lat_max']:.2f} s | | |",
              f"| 해석 3 s 이내 | {p['lat_ok']}/{p['n_lat']} | | |",
              "| 정지 키워드 지연 | 0 s (LLM 안 거침) | | |", "",
              "| 유형 | 맞음 |", "|---|---|"]
        L += [f"| {c} | {a}/{b} |" for c, (a, b) in p["cats"].items()]
        if p["wrong"]:
            L += ["", "틀린 것:"]
            L += [f"- \"{r['text']}\" → 기대 `{r['expected']}`, 결과 `{r['decision']}` (LLM 출력 `{r['llm_output']}`)"
                  for r in p["wrong"]]
        L += [""]
    if nav:
        L += ["## 2. 주행 (핵심 조건 20회 · 나머지 10회)", "",
              "명령을 검증 노드 입력에 바로 넣어 주행만 측정 (언어모델 편차 제외). 목적지는 장소 6곳 중 무작위(직전과 다른 곳, 모든 조건 같은 순서), "
              "다음 회차는 이전 도착 지점에서 출발. 성공 = 제한 시간(시뮬 150 s) 안에 Nav2 도착. 오차는 Gazebo 참값 위치와 목표의 거리. "
              "시뮬은 2배속(`rtf:=2.0`).", "",
              "| 조건 | 도착 성공 | 오차 중앙값 / 90% [m] | 성공 & 오차 ≤ 0.3 m | 위치 추정 오차 중앙값 [m] | 주행 시간 중앙값 [s] | 출발 지연 중앙값 / 최대 [s] |",
              "|---|---|---|---|---|---|---|"]
        for c, s in nav.items():
            L.append(f"| {LABEL[c]} | {s['succ']:.0%} ({s['n_ok']}/{s['n']}) | {s['err_med']:.2f} / {s['err_p90']:.2f} | "
                     f"{s['err_ok']:.0%} | {s['amcl_med']:.2f} | {s['dur_med']:.0f} | {s['lat_med']:.2f} / {s['lat_max']:.2f} |")
        L += ["", "![노이즈 강도별 도착 성공률](figures/success_vs_noise.png)", "",
              "![조건별 최종 위치 오차](figures/final_error.png)", ""]
        fails = [(c, f) for c, s in nav.items() for f in s["fails"]]
        if fails:
            L += ["실패한 회차:", ""] + [f"- {LABEL[c]}: {f}" for c, f in fails] + [""]
        L += ["### 목표 대비", "", "| 목표 | 결과 | |", "|---|---|---|"]
        if "clean" in nav:
            L.append(f"| 노이즈 없음 도착 ≥ 90% | {nav['clean']['succ']:.0%} | {mark(nav['clean']['succ'] >= 0.9)} |")
        if "baseline" in nav:
            L.append(f"| 기준 노이즈 도착 ≥ 80% | {nav['baseline']['succ']:.0%} | {mark(nav['baseline']['succ'] >= 0.8)} |")
        allerr = [e for s in nav.values() for e in s["errs"]]
        if allerr:
            L.append(f"| 최종 오차 ≤ 0.3 m (성공한 전 회차) | {sum(e <= 0.3 for e in allerr)}/{len(allerr)} | "
                     f"{mark(all(e <= 0.3 for e in allerr))} |")
        if parse and nav:
            p = next(iter(parse.values()))
            disp = max(s["lat_med"] for s in nav.values())
            L.append(f"| 명령 → 출발 ≤ 3 s | 해석 중앙값 {p['lat_med']:.2f} s + 출발 {disp:.2f} s ≈ {p['lat_med'] + disp:.2f} s "
                     f"(해석 최대 {p['lat_max']:.2f} s) | {mark(p['lat_med'] + disp <= 3)} |")
        L.append("")
        L += LIMITS
    open(os.path.join(HERE, "RESULTS.md"), "w", encoding="utf8").write("\n".join(L))


LIMITS = [
    "## 3. 한계와 개선안", "",
    "**최종 오차 ≤ 0.3 m 미달.** 원인은 두 가지가 더해진 것이다.",
    "",
    "1. Nav2 도착 판정 허용 거리(`xy_goal_tolerance`)가 0.25 m 라서, 로봇이 *자기가 추정한* 위치로 목표 0.25 m 안에 들어오면 멈춘다.",
    "2. 그 추정 위치(AMCL)가 참값과 중앙값 0.1 m 정도 어긋난다.",
    "",
    "그래서 참값 기준 오차가 0.3 m 근처에 몰린다. 오도메트리 오차가 클수록 추정 오차가 커져 중앙값이 0.22 → 0.31 m 로 오른다.",
    "",
    "개선안은 허용 거리를 0.1 m 정도로 줄이는 것이다. 목표 근처에서 미세 조정하는 시간이 늘어 주행 시간은 조금 길어질 것으로 예상한다.",
    "전체 재측정(약 1시간 20분)은 하지 않았다.",
    "",
    "**그 밖의 한계**",
    "",
    "- 시뮬레이션만 했다. 실제 로봇에서는 바닥 미끄러짐, 센서 지연, 사람이 많은 복도처럼 여기서 넣은 노이즈 모델 밖의 상황이 생긴다.",
    "- 지도를 SLAM 이 아니라 월드 파일에서 바로 만들었다. 실제 환경에서는 지도 자체의 오차가 더해진다.",
    "- 해석 평가는 직접 만든 명령 50개라 표현이 한정적이다. 실제 사용자 발화로 넓히면 정확도가 내려갈 수 있다.",
    "- 해석 오답 1건(\"빨리 …\" → 속도 변경으로 해석돼 거부)은 안전한 쪽(거부)으로 틀렸지만, 부사를 행동으로 읽는 경향은 프롬프트 예시로 보완할 여지가 있다.",
    "- 핵심 조건 외에는 10회씩이라 성공률 100% 도 신뢰구간이 넓다 (10/10 의 95% 하한 약 69%).",
    "",
]


def main():
    setup_font()
    os.makedirs(FIG, exist_ok=True)
    nav = nav_summary() if os.path.exists(os.path.join(RES, "nav_runs.csv")) else {}
    if nav:
        curves(nav)
        errors(nav)
    write_md(nav, parse_summary())
    print("→ eval/RESULTS.md, eval/figures/")


if __name__ == "__main__":
    main()
