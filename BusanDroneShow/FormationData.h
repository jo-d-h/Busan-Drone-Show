#pragma once
#include "ShowPlan.h"
#include "Types.h"
// 승인된 장면 시안의 점 데이터입니다. FormationData.cpp 는 tools/formation_design/export.py 가
// 만든 파일이며, 모양을 바꿀 때는 그 폴더의 생성 스크립트를 고친 뒤 다시 내보냅니다.
namespace FormationData
{
struct Point
{
    float x, y;                         // 세계 좌표(미터), 정면 시점
    unsigned char r, g, b, brightness; // 0~255
    DroneGroup group;
    unsigned char stage; // 장면 안 등장 단계(1부터)
    MotionPart part;
};
struct Pivot
{
    MotionPart part;
    float x, y, radius; // 날개 기준점 또는 불꽃 중심과 반지름(미터)
};
struct Table
{
    const Point *points;
    int count;
    const Pivot *pivots;
    int pivotCount;
};
// 데이터가 없는 장면(부기, 컨테이너선)은 count == 0 을 돌려줍니다.
Table Get(ShowPlan::Scene scene);
} // namespace FormationData
