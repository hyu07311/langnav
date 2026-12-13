"""한국어 명령 → {"place", "action"} JSON (Claude, 출력 형식은 JSON 스키마로 강제)

ROS 와 무관하게 쓸 수 있다 (eval/parse_eval.py 가 직접 호출).
LLM 은 좌표를 만들지 않는다: place 는 장소 사전의 이름(또는 UNKNOWN) 중 하나, action 은 정해진 목록 중 하나만 고른다.
"""
import json
import time

import anthropic
import yaml

DEFAULT_MODEL = "claude-opus-5-5"


def load_catalog(path):
    with open(path, encoding="utf8") as f:
        return yaml.safe_load(f)


def is_stop(text, catalog):
    """정지 키워드 — LLM 을 거치지 않는 빠른 경로."""
    t = text.strip().lower()
    return any(k.lower() in t for k in catalog.get("stop_keywords", []))


class CommandParser:
    def __init__(self, catalog, model=DEFAULT_MODEL, effort="low"):
        self.client = anthropic.Anthropic()
        self.model, self.effort = model, effort
        places = [p["name"] for p in catalog["places"]]
        restricted = [p["name"] for p in catalog.get("restricted_places", [])]
        forbidden = [a["name"] for a in catalog.get("forbidden_actions", [])]
        self.schema = {
            "type": "object",
            "properties": {
                "place": {"type": "string", "enum": places + restricted + ["UNKNOWN"]},
                "action": {"type": "string", "enum": ["go", "stop"] + forbidden + ["unsupported"]},
            },
            "required": ["place", "action"],
            "additionalProperties": False,
        }
        self.system = self._system_prompt(catalog)
        self.use_tool = False     # 게이트웨이가 output_config.format 을 거부하면 strict tool 로 바꾼다

    @staticmethod
    def _system_prompt(catalog):
        def line(p):
            alias = ", ".join(p.get("aliases", []))
            return f"- {p['name']}" + (f" (다르게 부르는 말: {alias})" if alias else "")

        places = "\n".join(line(p) for p in catalog["places"])
        restricted = "\n".join(line(p) for p in catalog.get("restricted_places", [])) or "- (없음)"
        forbidden = "\n".join(f"- {a['name']}: {a['reason']}" for a in catalog.get("forbidden_actions", []))
        return f"""너는 학과 건물 안을 다니는 실내 이동 로봇의 명령 해석기다.
사용자의 한국어 명령을 {{"place": ..., "action": ...}} 로 바꾼다. 좌표나 다른 정보는 절대 만들지 않는다.

## 갈 수 있는 장소 (place 는 반드시 아래의 정식 이름 그대로)
{places}

## 이름은 있지만 출입 제한인 장소 (사용자가 여기로 가라고 하면 이 이름을 그대로 고른다 — 거부는 다음 단계가 한다)
{restricted}

## action
- go: 위 장소 중 하나로 이동
- stop: 멈추라는 뜻 (place 는 UNKNOWN)
- 아래 행동을 요청하면 해당 이름을 고른다 (거부는 다음 단계가 한다):
{forbidden}
- unsupported: 그 밖에 이동이 아닌 요청 (잡담, 질문, 물건 집기 등)

## 규칙
- 별칭 · 구어체 · 오타는 정식 이름으로 바꾼다 (예: "과사 가줘" → 학과사무실).
- 목록에 없는 장소(예: 없는 호실, 다른 건물)이거나 어느 장소인지 정할 수 없으면 place 는 UNKNOWN.
- 장소가 둘 이상이면 마지막 목적지 하나만 고른다. 확실하지 않으면 추측하지 말고 UNKNOWN.
- 이동 요청인데 금지 행동이 함께 있으면(예: "문 열고 실습실 가") 금지 행동을 고른다."""

    def parse(self, text):
        """→ (LLM 출력 원문 JSON 문자열, 지연 초)."""
        t0 = time.monotonic()
        if not self.use_tool:
            try:
                r = self.client.messages.create(
                    model=self.model, max_tokens=1024, system=self.system,
                    messages=[{"role": "user", "content": text}],
                    output_config={"effort": self.effort,
                                   "format": {"type": "json_schema", "schema": self.schema}})
                out = next((b.text for b in r.content if b.type == "text"), "")
                return out, time.monotonic() - t0
            except anthropic.BadRequestError:
                self.use_tool = True    # 이 게이트웨이는 JSON 스키마 출력을 지원하지 않음 → 이후 strict tool
        r = self.client.messages.create(
            model=self.model, max_tokens=1024, system=self.system + "\n\n결과는 반드시 submit 도구로 낸다.",
            messages=[{"role": "user", "content": text}],
            output_config={"effort": self.effort},
            tools=[{"name": "submit", "description": "해석 결과 제출", "strict": True, "input_schema": self.schema}])
        tu = next((b for b in r.content if b.type == "tool_use"), None)
        out = json.dumps(tu.input, ensure_ascii=False) if tu else next(
            (b.text for b in r.content if b.type == "text"), "")
        return out, time.monotonic() - t0
