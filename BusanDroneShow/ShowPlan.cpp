#include "ShowPlan.h"
#include "Config.h"
#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <string>
namespace ShowPlan
{
namespace
{
// All drones move together while dark. Stage windows are post-arrival light cues.
const SceneTiming referenceTable[Config::SceneCount] = {
    {Waves, 4, 10, {{10, 10.6}, {10.65, 11.35}}, 16},
    {Bugi, 16, 22, {{22, 22.45}, {22.55, 23}, {23.1, 23.7}}, 28},
    {Ship, 28, 34, {{34, 34.45}, {34.6, 35.05}, {35.2, 35.65}, {35.8, 36.25}}, 40},
    {Bridge, 40, 46, {{46, 46.45}, {46.65, 47.1}, {47.3, 47.75}, {47.95, 48.5}}, 53},
    {Cinema, 53, 59, {{59, 59.6}, {59.75, 60.35}, {60.5, 61.3}}, 66},
    {Finale, 66, 72, {{72, 72.8}, {72.8, 73.1}}, Config::ReferenceShowDuration},
};
std::vector<SceneTiming> table(referenceTable, referenceTable + Config::SceneCount);
double clamp(double x)
{
    return std::max(0.0, std::min(1.0, x));
}
double smooth(double x)
{
    x = clamp(x);
    return x * x * (3 - 2 * x);
}
double smoother(double x)
{
    x = clamp(x);
    return x * x * x * (10 + x * (-15 + 6 * x));
}
void fail(Scene s, const std::string &why)
{
    throw std::logic_error(std::string("Timetable error in ") + Name(s) + ": " + why);
}
} // namespace
double Duration()
{
    return table.back().holdEnd;
}
double ReferenceHoldDuration(Scene scene)
{
    const auto &t = referenceTable[int(scene)];
    return t.holdEnd - t.moveEnd;
}
void Configure(const std::vector<double> &moves, const std::vector<double> &holds)
{
    if (moves.size() != Config::SceneCount || holds.size() != Config::SceneCount)
        throw std::invalid_argument("Timeline size mismatch");
    double cursor = Config::IntroHoldDuration + Config::IntroDepthDuration;
    for (int s = 0; s < Config::SceneCount; ++s)
    {
        auto &t = table[s];
        const auto &r = referenceTable[s];
        t = r;
        t.moveStart = cursor;
        t.moveEnd = cursor + moves[s];
        for (auto &w : t.stages)
        {
            w.start += t.moveEnd - r.moveEnd;
            w.end += t.moveEnd - r.moveEnd;
        }
        t.holdEnd = t.moveEnd + holds[s];
        cursor = t.holdEnd;
    }
}
const SceneTiming &Timing(Scene scene)
{
    if (int(scene) < 0 || int(scene) >= Config::SceneCount)
        throw std::out_of_range("Scene index");
    return table[int(scene)];
}
void ValidateTimetable(const int stageCounts[])
{
    const double eps = 1e-9;
    for (int i = 0; i < Config::SceneCount; ++i)
    {
        const auto &t = table[i];
        if (int(t.scene) != i || !(t.moveStart < t.moveEnd && t.moveEnd < t.holdEnd))
            fail(Scene(i), "invalid movement or hold interval");
        if (t.stages.empty() || int(t.stages.size()) != stageCounts[i])
            fail(t.scene, "lighting stage count differs from formation metadata");
        for (int k = 0; k < int(t.stages.size()); ++k)
        {
            auto w = t.stages[k];
            if (w.start < t.moveEnd - eps || !(w.start < w.end) ||
                w.end > t.holdEnd - Config::DepartureFadeSeconds + eps)
                fail(t.scene, "lighting cue must fit after arrival and before departure fade");
            if (k && w.start < t.stages[k - 1].end - eps)
                fail(t.scene, "lighting stages overlap");
        }
        if (i && std::abs(table[i - 1].holdEnd - t.moveStart) > eps)
            fail(t.scene, "movement must start at the previous scene's hold end");
    }
    if (std::abs(table[0].moveStart - Config::IntroHoldDuration - Config::IntroDepthDuration) > eps)
        fail(Waves, "first movement must follow the initial depth preparation");
    if (!std::isfinite(Duration()) || Duration() <= 0)
        fail(Finale, "invalid show duration");
}
double MovementProgress(Scene scene, double t)
{
    const auto &w = Timing(scene);
    return smoother((t - w.moveStart) / (w.moveEnd - w.moveStart));
}
double StageProgress(Scene scene, int stage, double t)
{
    const auto &timing = Timing(scene);
    int index = std::max(1, std::min(int(timing.stages.size()), stage)) - 1;
    const auto &w = timing.stages[index];
    return smooth((t - w.start) / (w.end - w.start));
}
int StageAt(Scene scene, double t)
{
    const auto &timing = Timing(scene);
    if (t < timing.moveEnd)
        return 0;
    for (int k = 0; k < int(timing.stages.size()); ++k)
        if (t < timing.stages[k].end)
            return k + 1;
    return int(timing.stages.size()) + 1;
}
double DepartureFade(Scene scene, double t)
{
    if (scene == Finale)
        return 1;
    return 1 - smooth((t - (HoldEnd(scene) - Config::DepartureFadeSeconds)) /
                      Config::DepartureFadeSeconds);
}
Cue At(double t)
{
    t = std::max(0.0, std::min(Duration(), t));
    Cue cue;
    cue.time = t;
    if (t < table[0].moveEnd)
    {
        cue.introduction = true;
        cue.moving = t >= table[0].moveStart;
        cue.depthBlend = smoother((t - Config::IntroHoldDuration) / Config::IntroDepthDuration);
        cue.progress = clamp((t - table[0].moveStart) / (table[0].moveEnd - table[0].moveStart));
    }
    else
    {
        int index = 0;
        for (int s = 0; s < Config::SceneCount; ++s)
            if (t >= table[s].moveEnd)
                index = s;
        cue.current = Scene(index);
        cue.next = Scene(std::min(index + 1, Config::SceneCount - 1));
        if (index < Config::SceneCount - 1 && t >= table[index].holdEnd)
        {
            const auto &n = table[index + 1];
            cue.moving = true;
            cue.progress = clamp((t - n.moveStart) / (n.moveEnd - n.moveStart));
        }
    }
    cue.blend = smoother(cue.progress);
    return cue;
}
double PreviewTime(Scene scene)
{
    if (scene == Finale)
        return HoldStart(scene) +
               HoldDuration(scene) * Config::FinalePreviewTime / Config::FinaleMotionReference;
    return Timing(scene).stages.back().end + .15;
}
double HoldStart(Scene scene)
{
    return Timing(scene).moveEnd;
}
double HoldEnd(Scene scene)
{
    return Timing(scene).holdEnd;
}
double HoldDuration(Scene scene)
{
    return HoldEnd(scene) - HoldStart(scene);
}
const char *Name(Scene scene)
{
    static const char *names[] = {"WAVES / SEAGULLS",      "BUGI",
                                  "BUSAN CONTAINER SHIP",  "GWANGAN BRIDGE",
                                  "BUSAN CINEMA CENTER", "BUSAN / LIGHT FINALE"};
    return names[int(scene)];
}
} // namespace ShowPlan
