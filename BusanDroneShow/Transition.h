#pragma once
#include "Types.h"
#include "ShowPlan.h"
#include "SceneMotion.h"
#include <string>
namespace Transition
{
struct Assignment
{
    // moveStage is retained for compatibility; it now means the LIGHT reveal stage.
    int droneId = 0, targetIndex = 0, moveStage = 1, channel = 0, preference = 0;
    DroneGroup sourceGroup = DroneGroup::IDLE, targetGroup = DroneGroup::IDLE;
};
struct PlanInfo
{
    int sourceScene = -1;
    ShowPlan::Scene targetScene = ShowPlan::Waves;
    int stageCount = 1, channelCount = 1;
    double assignmentCost = 0, identityCost = 0;
    double meanDistance = 0, identityMeanDistance = 0, maxAbsDepth = 0;
    double maxMoveDistance = 0, minimumMoveSeconds = 0, peakSpeed = 0, peakAcceleration = 0;
    double motionSeconds = 0, motionSpeedBound = 0, motionAccelerationBound = 0;
    std::vector<Assignment> assignments;
};
void Prepare();
DroneFleet Evaluate(double seconds);
// Read-only cached plans. Every persistent ID is assigned to one target in its row.
const PlanInfo &GetPlan(ShowPlan::Scene targetScene);
// Eased 0..1 LIGHT reveal. Movement is shared by all groups and uses MovementProgress.
double GroupProgressAt(ShowPlan::Scene targetScene, int stage, double seconds);
// 0 = moving; 1..N = light reveal; N+1 = fully revealed. Absolute show seconds.
int StageAt(ShowPlan::Scene targetScene, double seconds);
double MaximumAbsDepth();
const DroneFleet &GetArrivalPose(ShowPlan::Scene scene);
const DroneFleet &GetDeparturePose(ShowPlan::Scene scene);
const DroneFleet &GetSourcePose(ShowPlan::Scene targetScene);
bool SaveAssignments(const std::string &path);
bool SaveTimings(const std::string &path);
const SceneMotion::Plan &GetMotionPlan(ShowPlan::Scene scene);
double TimeForMotion(ShowPlan::Scene scene, double referenceSeconds);
} // namespace Transition
