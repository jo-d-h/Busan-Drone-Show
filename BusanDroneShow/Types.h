#pragma once
#include <vector>
struct Vec3
{
    double x = 0, y = 0, z = 0;
};
struct Light
{
    float r = 1, g = 1, b = 1, brightness = 1;
};

// 드론이 대형의 어느 부분을 표현하는지 구분하는 이름입니다.
enum class DroneGroup
{
    IDLE,         // 대기 또는 아직 그룹을 지정하지 않은 드론
    WAVE_LINE,    // 파도 줄
    SPRAY,        // 물보라
    GULL,         // 갈매기
    BUGI_OUTLINE, // 부기 몸통 외곽선
    BUGI_FACE,    // 부기 눈과 부리
    BUGI_DETAIL,  // 부기 안경, 팔, 운동화와 동백 장식
    HULL,         // 컨테이너선 선체
    CABIN,        // 선실과 마스트
    BOX_1,        // 컨테이너 1층
    BOX_2,        // 컨테이너 2층
    BOX_3,        // 컨테이너 3층
    PIER,         // 광안대교 교각과 주탑
    DECK_LOW,     // 광안대교 하판
    DECK_UP,      // 광안대교 상판
    CABLE,        // 광안대교 주케이블과 수직 지지줄
    BASE,         // 영화의전당 하단 바닥
    SIDE,         // 영화의전당 왼쪽 건물과 오른쪽 기둥
    ROOF,         // 영화의전당 지붕
    TEXT,         // 피날레 BUSAN 글자
    FIREWORK      // 피날레 불꽃
};

// 같은 대형 그룹 안에서 실제로 움직일 부분을 구분합니다.
enum class MotionPart
{
    NONE,
    GULL_LEFT_WING,
    GULL_RIGHT_WING,
    BUGI_LEFT_ARM,
    BUGI_RIGHT_ARM,
    FIREWORK_1,
    FIREWORK_2,
    FIREWORK_3
};
struct MotionTag
{
    MotionPart part = MotionPart::NONE;
    Vec3 pivot; // 날개·팔의 기준점 또는 불꽃 중심 (미터)
    double radius = 0;
    double phase = 0; // 재생마다 같은 점별 위상, 0~1
    bool trail = false;
};

struct DroneState
{
    int id = 0;
    Vec3 position, velocity;
    Light light;

    // 목표 대형을 만들 때 지정합니다. 실제 이동 시각은 시간표에서 정합니다.
    DroneGroup group = DroneGroup::IDLE;
    int stage = 0; // 장면 안의 등장 단계: 0은 미지정, 1부터 형성 순서
    MotionTag motion;
};
using DroneFleet = std::vector<DroneState>;
