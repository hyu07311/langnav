#include "langnav_cpp/validator.hpp"

#include <json/json.h>
#include <yaml-cpp/yaml.h>

#include <memory>
#include <sstream>
#include <stdexcept>

namespace langnav
{

Catalog Catalog::load(const std::string & yaml_path)
{
  YAML::Node root;
  try {
    root = YAML::LoadFile(yaml_path);
  } catch (const YAML::Exception & e) {
    throw std::runtime_error("장소 사전을 읽을 수 없음: " + yaml_path + " (" + e.what() + ")");
  }
  Catalog c;
  for (const auto & p : root["places"]) {
    c.places.push_back({p["name"].as<std::string>(), p["x"].as<double>(), p["y"].as<double>(),
        p["yaw"].as<double>(0.0)});
  }
  for (const auto & p : root["restricted_places"]) {
    c.restricted[p["name"].as<std::string>()] = p["reason"].as<std::string>("출입 제한 구역");
  }
  for (const auto & a : root["forbidden_actions"]) {
    c.forbidden_actions[a["name"].as<std::string>()] = a["reason"].as<std::string>("금지된 행동");
  }
  if (c.places.empty()) {
    throw std::runtime_error("장소 사전이 비어 있음: " + yaml_path);
  }
  return c;
}

const Place * Catalog::find(const std::string & name) const
{
  for (const auto & p : places) {
    if (p.name == name) {
      return &p;
    }
  }
  return nullptr;
}

namespace
{
Decision reject(const std::string & reason)
{
  Decision d;
  d.verdict = Verdict::kReject;
  d.reason = reason;
  return d;
}
}  // namespace

Decision validate(const std::string & llm_output, const Catalog & catalog)
{
  // 1) JSON 형식 — 엄격 모드: 중복 키 · 뒤에 붙은 글자 · 주석 거부
  Json::CharReaderBuilder builder;
  Json::CharReaderBuilder::strictMode(&builder.settings_);
  std::unique_ptr<Json::CharReader> reader(builder.newCharReader());
  Json::Value v;
  std::string err;
  const char * begin = llm_output.data();
  if (!reader->parse(begin, begin + llm_output.size(), &v, &err)) {
    return reject("형식 오류: JSON 이 아님");
  }

  // 2) 키 · 타입 — 정확히 place, action 두 개의 문자열
  if (!v.isObject()) {
    return reject("형식 오류: JSON 객체가 아님");
  }
  if (v.size() != 2 || !v.isMember("place") || !v.isMember("action")) {
    return reject("형식 오류: 키는 place, action 두 개여야 함");
  }
  if (!v["place"].isString() || !v["action"].isString()) {
    return reject("형식 오류: place, action 은 문자열이어야 함");
  }
  const std::string place = v["place"].asString();
  const std::string action = v["action"].asString();

  // 3) 행동
  if (action == "stop") {
    Decision d;
    d.verdict = Verdict::kStop;
    return d;
  }
  if (auto it = catalog.forbidden_actions.find(action); it != catalog.forbidden_actions.end()) {
    return reject("금지된 행동: " + it->second);
  }
  if (action != "go") {
    return reject("지원하지 않는 행동: " + action);
  }

  // 4) 장소 — 좌표는 사전에서만 가져온다 (LLM 은 이름만)
  if (auto it = catalog.restricted.find(place); it != catalog.restricted.end()) {
    return reject(place + " 에는 갈 수 없음: " + it->second);
  }
  const Place * p = catalog.find(place);
  if (p == nullptr) {
    return reject(place == "UNKNOWN" ? "어느 장소인지 알 수 없음 — 등록된 장소 이름으로 다시 말해 주세요"
                                     : "등록되지 않은 장소: " + place);
  }
  Decision d;
  d.verdict = Verdict::kGo;
  d.place = *p;
  return d;
}

}  // namespace langnav
