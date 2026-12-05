#pragma once
#include "Types.h"
#include "ShowPlan.h"
namespace SceneMotion
{
struct Plan
{
    ShowPlan::Scene scene = ShowPlan::Waves;
    DroneFleet base;
    std::vector<std::vector<Vec3>> controls;
    double referenceDuration = 0, referenceStep = 0, duration = 0;
    double speedBound = 0, accelerationBound = 0;
};
// Positive cubic B-spline weights preserve row gaps while smoothing all motion.
// Derivative control bounds certify every ID, including unlit reserve points.
Plan Build(ShowPlan::Scene scene, const DroneFleet &base, double referenceDuration);
void Remap(Plan &plan, const std::vector<int> &slotForId);
DroneFleet Evaluate(const Plan &plan, double elapsed);
double TimeForReference(const Plan &plan, double referenceSeconds);
// base is the canonical completed formation in persistent-ID order.
// elapsed/duration are show seconds inside that scene's hold interval.
// Convenience for tests/editor use. Runtime uses the cached Plan above.
DroneFleet Apply(ShowPlan::Scene scene, const DroneFleet &base, double elapsed, double duration);
const char *Label(ShowPlan::Scene scene);
} // namespace SceneMotion
