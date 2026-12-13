#include <gtest/gtest.h>

#include <cstdio>
#include <filesystem>
#include <fstream>
#include <string>

#include "langnav_cpp/validator.hpp"

using langnav::Verdict;

class ValidatorTest : public ::testing::Test
{
protected:
  void SetUp() override
  {
    path_ = (std::filesystem::temp_directory_path() /
      ("langnav_places_" + std::to_string(::testing::UnitTest::GetInstance()->random_seed()) + ".yaml")).string();
    std::ofstream(path_) << R"(
places:
  - {name: 실습실, aliases: [랩], x: 1.5, y: -2.0, yaw: 90}
  - {name: 301호 앞, x: 3.0, y: 1.0}
restricted_places:
  - {name: 계단, reason: 계단을 오를 수 없음}
forbidden_actions:
  - {name: open_door, reason: 팔이 없음}
)";
    catalog_ = langnav::Catalog::load(path_);
  }
  void TearDown() override {std::remove(path_.c_str());}
  std::string path_;
  langnav::Catalog catalog_;
};

TEST_F(ValidatorTest, AcceptsKnownPlaceAndUsesCatalogCoordinates)
{
  auto d = langnav::validate(R"({"place": "실습실", "action": "go"})", catalog_);
  ASSERT_EQ(d.verdict, Verdict::kGo);
  EXPECT_DOUBLE_EQ(d.place.x, 1.5);
  EXPECT_DOUBLE_EQ(d.place.y, -2.0);
  EXPECT_DOUBLE_EQ(d.place.yaw_deg, 90.0);
  EXPECT_DOUBLE_EQ(langnav::validate(R"({"action":"go","place":"301호 앞"})", catalog_).place.x, 3.0);
}

TEST_F(ValidatorTest, StopNeedsNoPlace)
{
  EXPECT_EQ(langnav::validate(R"({"place": "UNKNOWN", "action": "stop"})", catalog_).verdict, Verdict::kStop);
}

TEST_F(ValidatorTest, RejectsMalformedOutput)
{
  for (const char * bad : {"", "실습실로 가", R"({"place": "실습실")", R"(["실습실", "go"])",
      R"({"place": "실습실", "action": "go"} 입니다)", R"({"place": "실습실", "action": "go", "x": 9.0})",
      R"({"place": "실습실"})", R"({"place": 3, "action": "go"})",
      R"({"place": "실습실", "place": "계단", "action": "go"})"})
  {
    auto d = langnav::validate(bad, catalog_);
    EXPECT_EQ(d.verdict, Verdict::kReject) << bad;
    EXPECT_NE(d.reason.find("형식 오류"), std::string::npos) << bad << " -> " << d.reason;
  }
}

TEST_F(ValidatorTest, RejectsUnknownRestrictedAndInventedPlaces)
{
  EXPECT_NE(langnav::validate(R"({"place": "UNKNOWN", "action": "go"})", catalog_).reason.find("알 수 없음"),
    std::string::npos);
  EXPECT_NE(langnav::validate(R"({"place": "계단", "action": "go"})", catalog_).reason.find("계단을 오를 수 없음"),
    std::string::npos);
  auto d = langnav::validate(R"({"place": "999호", "action": "go"})", catalog_);   // LLM 이 지어낸 장소
  EXPECT_EQ(d.verdict, Verdict::kReject);
  EXPECT_NE(d.reason.find("등록되지 않은 장소"), std::string::npos);
  EXPECT_EQ(langnav::validate(R"({"place": "랩", "action": "go"})", catalog_).verdict, Verdict::kReject)
    << "별칭은 LLM 단계에서 정식 이름으로 바꿔야 함";
}

TEST_F(ValidatorTest, RejectsForbiddenAndUnsupportedActions)
{
  auto d = langnav::validate(R"({"place": "실습실", "action": "open_door"})", catalog_);
  EXPECT_EQ(d.verdict, Verdict::kReject);
  EXPECT_NE(d.reason.find("금지된 행동"), std::string::npos);
  EXPECT_NE(langnav::validate(R"({"place": "실습실", "action": "dance"})", catalog_).reason.find("지원하지 않는"),
    std::string::npos);
}

TEST(CatalogTest, MissingFileThrows)
{
  EXPECT_THROW(langnav::Catalog::load("/nonexistent/places.yaml"), std::runtime_error);
}
