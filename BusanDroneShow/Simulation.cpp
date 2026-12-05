#include "Simulation.h"
#include "ShowPlan.h"
#include "Transition.h"
#include "Config.h"
#include <algorithm>
namespace
{
DroneFleet fleet;
double timeSeconds = 0;
} // namespace
namespace Simulation
{
void Initialize(const DroneFleet &f, double startTime)
{
    fleet = f;
    timeSeconds = startTime;
}
const DroneFleet &GetDrones()
{
    return fleet;
}
double GetTime()
{
    return timeSeconds;
}
DroneFleet CalculateNextState(double dt)
{
    auto next = Transition::Evaluate(std::min(ShowPlan::Duration(), timeSeconds + dt));
    if (dt > 0)
        for (int i = 0; i < int(fleet.size()); ++i)
        {
            next[i].velocity.x = (next[i].position.x - fleet[i].position.x) / dt;
            next[i].velocity.y = (next[i].position.y - fleet[i].position.y) / dt;
            next[i].velocity.z = (next[i].position.z - fleet[i].position.z) / dt;
        }
    return next;
}
void ApplyNextState(const DroneFleet &next, double dt)
{
    fleet = next;
    timeSeconds = std::min(ShowPlan::Duration(), timeSeconds + dt);
}
} // namespace Simulation
