#pragma once
#include "Types.h"
namespace Collision
{
struct CollisionPair
{
    int firstId = 0, secondId = 0;
    double minimumDistance = 0;
};
struct Result
{
    bool hasCollision = false;
    bool separationCertified = false;
    bool columnPruned = false;
    bool rowPruned = false;
    int checkedPairCount = 0, maxCellOccupancy = 0;
    double elapsedMs = 0;
    std::vector<CollisionPair> pairs;
};
Result Check(const DroneFleet &currentFleet, const DroneFleet &nextFleet);
// Generic swept-grid path, retained as a fallback and correctness reference.
Result CheckGrid(const DroneFleet &currentFleet, const DroneFleet &nextFleet);
Result CheckAllPairs(const DroneFleet &currentFleet, const DroneFleet &nextFleet);
} // namespace Collision
