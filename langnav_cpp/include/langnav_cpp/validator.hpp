// LLM 출력 검증 — ROS 와 무관한 순수 로직 (단위 테스트 대상)
//
// 입력: LLM 이 낸 문자열. 기대 형식은 정확히 {"place": "<장소 이름>", "action": "<행동>"}
// 검사 순서: JSON 형식 → 키 · 타입 → 행동(허용 / 금지 / 모름) → 장소(사전 / 출입 제한 / 모름)
#pragma once

#include <map>
#include <string>
#include <vector>

namespace langnav
{

struct Place
{
  std::string name;
  double x{0.0}, y{0.0}, yaw_deg{0.0};
};

struct Catalog
{
  std::vector<Place> places;
  std::map<std::string, std::string> restricted;         // 이름 -> 거부 이유
  std::map<std::string, std::string> forbidden_actions;  // 행동 -> 거부 이유

  // places.yaml 을 읽는다. 실패하면 std::runtime_error.
  static Catalog load(const std::string & yaml_path);
  const Place * find(const std::string & name) const;
};

enum class Verdict { kGo, kStop, kReject };

struct Decision
{
  Verdict verdict{Verdict::kReject};
  std::string reason;     // 거부 이유 (사용자에게 그대로 보여줌)
  Place place;            // kGo 일 때 목적지
};

Decision validate(const std::string & llm_output, const Catalog & catalog);

}  // namespace langnav
