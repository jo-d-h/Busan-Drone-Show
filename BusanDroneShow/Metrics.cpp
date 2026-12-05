#include "Metrics.h"
#include <chrono>
#include <algorithm>
namespace
{
Metrics::Snapshot stats;
double total = 0;
int samples = 0;
auto previous = std::chrono::steady_clock::now();
} // namespace
namespace Metrics
{
void Reset()
{
    stats = Snapshot();
    total = 0;
    samples = 0;
    previous = std::chrono::steady_clock::now();
}
void RecordCheck(const Collision::Result &r)
{
    stats.cached = false;
    stats.separationCertified = r.separationCertified;
    stats.columnPruned = r.columnPruned;
    stats.rowPruned = r.rowPruned;
    stats.lastCheckMs = r.elapsedMs;
    total += r.elapsedMs;
    stats.meanCheckMs = total / ++samples;
    stats.maxCheckMs = std::max(stats.maxCheckMs, r.elapsedMs);
    stats.candidates = r.checkedPairCount;
    stats.maxCell = r.maxCellOccupancy;
}
void RecordCachedCheck()
{
    stats.cached = true;
    stats.separationCertified = false;
    stats.columnPruned = false;
    stats.rowPruned = false;
    stats.lastCheckMs = 0;
    stats.candidates = 0;
    stats.maxCell = 0;
}
void RecordFrame()
{
    auto now = std::chrono::steady_clock::now();
    double dt = std::chrono::duration<double>(now - previous).count();
    previous = now;
    if (dt > 0)
        stats.fps = stats.fps * .9 + .1 / dt;
}
Snapshot Get()
{
    return stats;
}
} // namespace Metrics
