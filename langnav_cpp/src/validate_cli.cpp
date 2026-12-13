// 오프라인 평가용: 표준 입력의 한 줄 = LLM 출력 하나 → 검증 노드와 같은 로직으로 판정해 한 줄씩 출력
//   go<TAB>장소   /   stop   /   reject<TAB>이유
// 사용: validate_cli places.yaml < outputs.txt   (eval/run_parse.py 가 사용)
#include <iostream>
#include <string>

#include "langnav_cpp/validator.hpp"

int main(int argc, char ** argv)
{
  if (argc != 2) {
    std::cerr << "usage: validate_cli <places.yaml>\n";
    return 2;
  }
  const auto catalog = langnav::Catalog::load(argv[1]);
  std::string line;
  while (std::getline(std::cin, line)) {
    const auto d = langnav::validate(line, catalog);
    switch (d.verdict) {
      case langnav::Verdict::kGo: std::cout << "go\t" << d.place.name << "\n"; break;
      case langnav::Verdict::kStop: std::cout << "stop\n"; break;
      case langnav::Verdict::kReject: std::cout << "reject\t" << d.reason << "\n"; break;
    }
    std::cout.flush();
  }
  return 0;
}
