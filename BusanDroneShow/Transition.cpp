#include "Transition.h"
#include "Formation.h"
#include "SceneMotion.h"
#include "Config.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iomanip>
#include <numeric>
#include <stdexcept>

namespace
{
std::vector<DroneFleet> arrivals, departures;
std::vector<SceneMotion::Plan> motions;
std::vector<Transition::PlanInfo> plans;
DroneFleet initialGrid, initialRows;
double maxDepth = 0;
double distance(const Vec3 &a, const Vec3 &b)
{
    double x = a.x - b.x, y = a.y - b.y, z = a.z - b.z;
    return std::sqrt(x * x + y * y + z * z);
}
double smooth(double x)
{
    x = std::max(0.0, std::min(1.0, x));
    return x * x * (3 - 2 * x);
}
// Gwangan Bridge cable LEDs: a light wave that runs from the centre toward both ends during the
// hold, starting once the last light-reveal stage has finished. Lighting only; positions are
// unchanged. One wave per 2.8 s of show time (about 1.75 s on screen at 1.6x), 60 m apart.
double cableFlow(double x, double sinceReveal)
{
    const double PI = 3.14159265358979323846, wavelength = 60.0, period = 2.8;
    double phase = 2 * PI * (std::abs(x) / wavelength - sinceReveal / period);
    double ease = smooth(sinceReveal / 1.0); // 0 until the reveal ends, then fades in over 1 s
    return 1 - ease * (.4 - .4 * std::sin(phase));
}
double requiredTime(double d)
{
    return std::max(1.875 * d / Config::MaxDroneSpeed,
                    std::sqrt((10 / std::sqrt(3.0)) * d / Config::MaxDroneAcceleration));
}
DroneFleet build(const DroneFleet &source, ShowPlan::Scene scene, const SceneMotion::Plan &motion,
                 Transition::PlanInfo &plan)
{
    const auto &raw = motion.base;
    auto physicalArrival = SceneMotion::Evaluate(motion, 0);
    DroneFleet assigned(Config::DroneCount);
    plan.targetScene = scene;
    plan.sourceScene = int(scene) - 1;
    plan.assignments.resize(Config::DroneCount);
    plan.maxAbsDepth = (Config::DroneCount / Config::Columns - 1) * Config::TrackSpacing * .5;
    // Within a depth row, preserve left-to-right order. With a shared interpolation
    // parameter, every x gap is a convex combination of endpoint gaps >=2.5m.
    // Different rows stay >=2.5m apart in z. No additional depth detours are needed.
    // This is constrained x-order matching, not globally nearest 3D assignment.
    for (int row = 0; row < Config::DroneCount / Config::Columns; ++row)
    {
        std::vector<int> from(Config::Columns), to(Config::Columns);
        std::iota(from.begin(), from.end(), row * Config::Columns);
        to = from;
        std::stable_sort(from.begin(), from.end(),
                         [&](int a, int b) { return source[a].position.x < source[b].position.x; });
        std::stable_sort(to.begin(), to.end(), [&](int a, int b)
                         { return physicalArrival[a].position.x < physicalArrival[b].position.x; });
        for (int rank = 0; rank < Config::Columns; ++rank)
        {
            int id = from[rank], slot = to[rank];
            if (rank &&
                (source[id].position.x - source[from[rank - 1]].position.x <
                     Config::TrackSpacing - 1e-7 ||
                 physicalArrival[slot].position.x - physicalArrival[to[rank - 1]].position.x <
                     Config::TrackSpacing - 1e-7))
                throw std::logic_error(
                    "Parallel route requires ordered endpoint x gaps >= track spacing");
            if (std::abs(source[id].position.z - physicalArrival[slot].position.z) > 1e-7)
                throw std::logic_error("Parallel route requires the same fixed depth row");
            assigned[id] = raw[slot];
            assigned[id].id = id;
            auto &entry = plan.assignments[id];
            entry.droneId = id;
            entry.targetIndex = slot;
            entry.sourceGroup = source[id].group;
            entry.targetGroup = assigned[id].group;
            entry.moveStage = std::max(1, assigned[id].stage); // Legacy field: LIGHT reveal stage.
            plan.stageCount = std::max(plan.stageCount, entry.moveStage);
            plan.assignmentCost +=
                std::abs(source[id].position.x - physicalArrival[slot].position.x);
            plan.identityCost += std::abs(source[id].position.x - physicalArrival[id].position.x);
            double d = distance(source[id].position, physicalArrival[slot].position);
            plan.meanDistance += d;
            plan.identityMeanDistance +=
                distance(source[id].position, physicalArrival[id].position);
            plan.maxMoveDistance = std::max(plan.maxMoveDistance, d);
        }
    }
    plan.meanDistance /= Config::DroneCount;
    plan.identityMeanDistance /= Config::DroneCount;
    plan.minimumMoveSeconds = requiredTime(plan.maxMoveDistance);
    double duration = std::max(6.0, std::ceil(plan.minimumMoveSeconds / Config::FixedTimeStep) *
                                        Config::FixedTimeStep);
    plan.peakSpeed = 1.875 * plan.maxMoveDistance / duration;
    plan.peakAcceleration = (10 / std::sqrt(3.0)) * plan.maxMoveDistance / (duration * duration);
    return assigned;
}
const char *groupName(DroneGroup group)
{
    static const char *names[] = {
        "IDLE",    "WAVE_LINE", "SPRAY", "GULL",  "BUGI_OUTLINE", "BUGI_FACE", "BUGI_DETAIL",
        "HULL",    "CABIN",     "BOX_1", "BOX_2", "BOX_3",        "PIER",      "DECK_LOW",
        "DECK_UP", "CABLE",     "BASE",  "SIDE",  "ROOF",         "TEXT",      "FIREWORK"};
    return names[int(group)];
}
} // namespace
namespace Transition
{
void Prepare()
{
    motions.clear();
    arrivals.clear();
    departures.clear();
    plans.clear();
    initialGrid = Formation::CreateInitialFormation();
    initialRows = initialGrid;
    for (auto &d : initialRows)
        d.position.z = (d.id / Config::Columns - (Config::DroneCount / Config::Columns - 1) * .5) *
                       Config::TrackSpacing;
    maxDepth = (Config::DroneCount / Config::Columns - 1) * Config::TrackSpacing * .5;
    if (Config::IntroDepthDuration + 1e-8 < requiredTime(maxDepth))
        throw std::logic_error("Initial depth preparation violates transition animation limits");
    std::vector<double> moveSeconds, holdSeconds;
    for (int s = 0; s < Config::SceneCount; ++s)
    {
        auto scene = ShowPlan::Scene(s);
        const auto &source = s ? departures.back() : initialRows;
        PlanInfo plan;
        auto motion = SceneMotion::Build(scene, Formation::Create(scene),
                                         ShowPlan::ReferenceHoldDuration(scene));
        auto target = build(source, scene, motion, plan);
        std::vector<int> slots;
        for (const auto &e : plan.assignments)
            slots.push_back(e.targetIndex);
        SceneMotion::Remap(motion, slots);
        arrivals.push_back(SceneMotion::Evaluate(motion, 0));
        departures.push_back(SceneMotion::Evaluate(motion, motion.duration));
        plan.motionSeconds = motion.duration;
        plan.motionSpeedBound = motion.speedBound;
        plan.motionAccelerationBound = motion.accelerationBound;
        moveSeconds.push_back(
            std::max(6.0, std::ceil(plan.minimumMoveSeconds / Config::FixedTimeStep) *
                              Config::FixedTimeStep));
        holdSeconds.push_back(motion.duration);
        motions.push_back(std::move(motion));
        plans.push_back(std::move(plan));
    }
    ShowPlan::Configure(moveSeconds, holdSeconds);
    int counts[Config::SceneCount];
    for (int s = 0; s < Config::SceneCount; ++s)
        counts[s] = plans[s].stageCount;
    ShowPlan::ValidateTimetable(counts);
}
const PlanInfo &GetPlan(ShowPlan::Scene scene)
{
    if (int(scene) < 0 || int(scene) >= int(plans.size()))
        throw std::logic_error("Prepare transition plans first");
    return plans[int(scene)];
}
double GroupProgressAt(ShowPlan::Scene scene, int stage, double t)
{
    GetPlan(scene);
    return ShowPlan::StageProgress(scene, stage, t);
}
int StageAt(ShowPlan::Scene scene, double t)
{
    GetPlan(scene);
    return ShowPlan::StageAt(scene, t);
}
double MaximumAbsDepth()
{
    return maxDepth;
}
const SceneMotion::Plan &GetMotionPlan(ShowPlan::Scene s)
{
    GetPlan(s);
    return motions[int(s)];
}
double TimeForMotion(ShowPlan::Scene s, double referenceSeconds)
{
    return ShowPlan::HoldStart(s) +
           SceneMotion::TimeForReference(GetMotionPlan(s), referenceSeconds);
}
const DroneFleet &GetArrivalPose(ShowPlan::Scene s)
{
    GetPlan(s);
    return arrivals[int(s)];
}
const DroneFleet &GetDeparturePose(ShowPlan::Scene s)
{
    GetPlan(s);
    return departures[int(s)];
}
const DroneFleet &GetSourcePose(ShowPlan::Scene s)
{
    GetPlan(s);
    return s == ShowPlan::Waves ? initialRows : departures[int(s) - 1];
}
DroneFleet Evaluate(double t)
{
    if (motions.empty())
        throw std::logic_error("Transition::Prepare must run first");
    auto cue = ShowPlan::At(t);
    t = cue.time;
    if (!cue.introduction && !cue.moving)
    {
        auto out =
            SceneMotion::Evaluate(motions[int(cue.current)], t - ShowPlan::HoldStart(cue.current));
        for (auto &d : out)
        {
            double light =
                d.group == DroneGroup::IDLE ? 0 : GroupProgressAt(cue.current, d.stage, t);
            if (cue.current == ShowPlan::Bridge && d.group == DroneGroup::CABLE)
                light *= cableFlow(d.position.x,
                                   t - ShowPlan::Timing(ShowPlan::Bridge).stages.back().end);
            d.light.brightness *= float(light * ShowPlan::DepartureFade(cue.current, t));
        }
        return out;
    }
    if (cue.introduction && !cue.moving)
    {
        auto out = initialGrid;
        double fade = 1 - smooth((t - (ShowPlan::Timing(ShowPlan::Waves).moveStart -
                                       Config::DepartureFadeSeconds)) /
                                 Config::DepartureFadeSeconds);
        for (int i = 0; i < Config::DroneCount; ++i)
        {
            out[i].position.z = initialRows[i].position.z * cue.depthBlend;
            out[i].light.brightness *= float(fade);
        }
        return out;
    }
    auto goal = cue.introduction ? ShowPlan::Waves : cue.next;
    const auto &a = GetSourcePose(goal);
    const auto &b = arrivals[int(goal)];
    double q = ShowPlan::MovementProgress(goal, t);
    auto out = b;
    for (int i = 0; i < Config::DroneCount; ++i)
    {
        out[i].position = {a[i].position.x + (b[i].position.x - a[i].position.x) * q,
                           a[i].position.y + (b[i].position.y - a[i].position.y) * q,
                           a[i].position.z};
        out[i].light.brightness = 0;
    }
    return out;
}
bool SaveAssignments(const std::string &path)
{
    std::ofstream file(path);
    if (!file)
        return false;
    file << "source_scene,target_scene,drone_id,target_index,source_group,target_group,reveal_"
            "stage,source_x,source_y,target_x,target_y,base_z\n"
         << std::setprecision(17);
    for (const auto &p : plans)
    {
        const auto &a = GetSourcePose(p.targetScene);
        const auto &b = GetArrivalPose(p.targetScene);
        for (const auto &e : p.assignments)
        {
            int i = e.droneId;
            file << p.sourceScene << ',' << int(p.targetScene) << ',' << i << ',' << e.targetIndex
                 << ',' << groupName(e.sourceGroup) << ',' << groupName(e.targetGroup) << ','
                 << e.moveStage << ',' << a[i].position.x << ',' << a[i].position.y << ','
                 << b[i].position.x << ',' << b[i].position.y << ',' << b[i].position.z << '\n';
        }
    }
    return bool(file);
}
bool SaveTimings(const std::string &path)
{
    std::ofstream f(path);
    f << "scene,move_start_s,move_end_s,minimum_move_s,max_distance_m,peak_speed_mps,peak_"
         "acceleration_mps2,reveal_end_s,hold_end_s,motion_duration_s,motion_speed_bound_mps,"
         "motion_acceleration_bound_mps2\n"
      << std::setprecision(12);
    for (const auto &p : plans)
    {
        const auto &t = ShowPlan::Timing(p.targetScene);
        f << ShowPlan::Name(p.targetScene) << ',' << t.moveStart << ',' << t.moveEnd << ','
          << p.minimumMoveSeconds << ',' << p.maxMoveDistance << ',' << p.peakSpeed << ','
          << p.peakAcceleration << ',' << t.stages.back().end << ',' << t.holdEnd << ','
          << p.motionSeconds << ',' << p.motionSpeedBound << ',' << p.motionAccelerationBound
          << '\n';
    }
    return bool(f);
}
} // namespace Transition
