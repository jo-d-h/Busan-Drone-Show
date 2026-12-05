#pragma once
#include <vector>
namespace ShowPlan
{
enum Scene
{
    Waves,
    Bugi,
    Ship,
    Bridge,
    Cinema,
    Finale
};
// Absolute show seconds. These windows now control LIGHTS after arrival.
struct StageWindow
{
    double start = 0, end = 0;
};
struct SceneTiming
{
    Scene scene = Waves;
    double moveStart = 0, moveEnd = 0;
    std::vector<StageWindow> stages;
    double holdEnd = 0;
};
struct Cue
{
    Scene current = Waves, next = Waves;
    double time = 0, blend = 0, progress = 0;
    bool introduction = false, moving = false;
    double depthBlend = 1;
};
Cue At(double seconds);
const char *Name(Scene scene);
const SceneTiming &Timing(Scene scene);
void ValidateTimetable(const int stageCounts[]);
void Configure(const std::vector<double> &moveSeconds, const std::vector<double> &holdSeconds);
double Duration();
double ReferenceHoldDuration(Scene scene);
// One common eased movement progress for ALL groups of this transition.
double MovementProgress(Scene scene, double seconds);
// Lighting progress only; it does not move drones.
double StageProgress(Scene scene, int stage, double seconds);
// 0 before arrival, 1..N during light reveals, N+1 when all groups are revealed.
int StageAt(Scene scene, double seconds);
double DepartureFade(Scene scene, double seconds);
double PreviewTime(Scene scene);
double HoldStart(Scene scene);
double HoldEnd(Scene scene);
double HoldDuration(Scene scene);
} // namespace ShowPlan
