#pragma once
#include "Types.h"
#include "ShowPlan.h"
namespace Formation
{
DroneFleet Create(ShowPlan::Scene scene);
DroneFleet CreateInitialFormation();
} // namespace Formation
