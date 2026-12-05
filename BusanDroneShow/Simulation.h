#pragma once
#include "Types.h"
namespace Simulation
{
void Initialize(const DroneFleet &initialFleet, double startTime = 0);
const DroneFleet &GetDrones();
double GetTime();
DroneFleet CalculateNextState(double deltaTime);
void ApplyNextState(const DroneFleet &nextFleet, double deltaTime);
} // namespace Simulation
