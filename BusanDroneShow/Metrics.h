#pragma once
#include "Collision.h"
namespace Metrics
{
struct Snapshot
{
    double fps = 0, lastCheckMs = 0, meanCheckMs = 0, maxCheckMs = 0;
    int candidates = 0, maxCell = 0;
    bool cached = false;
    bool separationCertified = false;
    bool columnPruned = false;
    bool rowPruned = false;
};
void RecordCheck(const Collision::Result &r);
void RecordFrame();
void RecordCachedCheck();
Snapshot Get();
void Reset();
} // namespace Metrics
