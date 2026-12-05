#include "Collision.h"
#include "Config.h"
#include "Formation.h"
#include "Transition.h"
#include "SceneMotion.h"
#include <algorithm>
#include <cmath>
#include <fstream>
#include <iostream>
#include <random>
#include <utility>
#include <sstream>
namespace
{
std::vector<std::pair<int, int>> keys(const Collision::Result &r)
{
    std::vector<std::pair<int, int>> k;
    for (auto &p : r.pairs)
        k.push_back({p.firstId, p.secondId});
    std::sort(k.begin(), k.end());
    return k;
}
DroneFleet pair(double x0, double x1)
{
    DroneFleet f(2);
    f[0].id = 0;
    f[1].id = 1;
    f[0].position.x = x0;
    f[1].position.x = x1;
    return f;
}
bool sameXY(const Vec3 &a, const Vec3 &b)
{
    return std::abs(a.x - b.x) < 1e-8 && std::abs(a.y - b.y) < 1e-8;
}
bool separatedRows(const DroneFleet &f)
{
    double previousMax = 0;
    for (int row = 0; row < int(f.size()) / Config::Columns; ++row)
    {
        double lo = 1e300, hi = -1e300;
        for (int col = 0; col < Config::Columns; ++col)
        {
            double z = f[row * Config::Columns + col].position.z;
            if (!std::isfinite(z))
                return false;
            lo = std::min(lo, z);
            hi = std::max(hi, z);
        }
        if (row && lo - previousMax < Config::TrackSpacing - 1e-7)
            return false;
        previousMax = hi;
    }
    return true;
}
} // namespace
namespace Tests
{
int RunCollisionTests()
{
    std::ofstream report("validation.txt");
    int checks = 0;
    bool pass = true;
    auto require = [&](bool ok, const char *why)
    {
        ++checks;
        if (!ok)
        {
            std::cerr << "FAIL " << why << "\n";
            report << "FAIL " << why << "\n";
            pass = false;
        }
    };
    auto a = pair(-3, 3), b = pair(3, -3);
    auto r = Collision::Check(a, b);
    require(r.pairs.size() == 1 && r.pairs[0].minimumDistance < 1e-10, "crossing between frames");
    a = pair(0, 2);
    require(!Collision::Check(a, a).hasCollision, "exact threshold");
    a = pair(-2.00001, -.00002);
    require(Collision::Check(a, a).hasCollision, "negative cell boundary");
    a = pair(0, 0);
    require(Collision::Check(a, a).hasCollision, "overlapping stationary pair");
    std::mt19937 gen(7901);
    std::uniform_real_distribution<double> pos(-12, 12), move(-3, 3);
    for (int trial = 0; trial < 40; ++trial)
    {
        DroneFleet from(80), to(80);
        for (int i = 0; i < 80; ++i)
        {
            from[i].id = to[i].id = i;
            from[i].position = {pos(gen), pos(gen), pos(gen)};
            to[i] = from[i];
            to[i].position.x += move(gen);
            to[i].position.y += move(gen);
            to[i].position.z += move(gen);
        }
        require(keys(Collision::Check(from, to)) == keys(Collision::CheckAllPairs(from, to)),
                "random exact pair-set comparison");
    }
    auto grid = Formation::CreateInitialFormation();
    require(grid.size() == Config::DroneCount, "initial square count");
    for (int i = 0; i < Config::DroneCount; ++i)
    {
        require(grid[i].id == i && grid[i].position.z == 0, "initial square IDs and flat depth");
        require(grid[i].position.x == (i % 50 - 24.5) * Config::TrackSpacing &&
                    grid[i].position.y == 30 + (i / 50) * Config::TrackSpacing,
                "initial square coordinates");
    }
    require(!Collision::CheckAllPairs(grid, grid).hasCollision, "initial square spacing");
    require(Collision::Check(grid, grid).separationCertified, "planar grid certificate");
    auto swapped = grid;
    std::swap(swapped[0].position, swapped[1].position);
    auto swapResult = Collision::Check(grid, swapped);
    require(!swapResult.separationCertified && swapResult.hasCollision,
            "column-order violation falls back");
    require(keys(swapResult) == keys(Collision::CheckAllPairs(grid, swapped)),
            "swap fallback exact pair set");
    auto overlap = grid;
    overlap[50].position = overlap[0].position;
    auto overlapResult = Collision::Check(overlap, overlap);
    require(!overlapResult.separationCertified && overlapResult.hasCollision,
            "row-slab violation falls back");
    require(keys(overlapResult) == keys(Collision::CheckAllPairs(overlap, overlap)),
            "overlap fallback exact pair set");
    auto verticalSwap = grid;
    std::swap(verticalSwap[0].position, verticalSwap[50].position);
    auto columnResult = Collision::Check(grid, verticalSwap);
    require(columnResult.columnPruned && columnResult.hasCollision,
            "within-column crossing uses exact pruned checks");
    require(keys(columnResult) == keys(Collision::CheckAllPairs(grid, verticalSwap)),
            "column-pruned crossing matches all pairs");
    auto depthGrid = grid;
    for (int i = 0; i < Config::DroneCount; ++i)
        depthGrid[i].position.z = (i / Config::Columns - 24.5) * Config::TrackSpacing;
    auto crossed = depthGrid;
    std::swap(crossed[0].position, crossed[1].position);
    auto rowResult = Collision::Check(depthGrid, crossed);
    require(rowResult.rowPruned && rowResult.hasCollision,
            "row pruning detects an in-row crossing");
    require(keys(rowResult) == keys(Collision::CheckAllPairs(depthGrid, crossed)),
            "row pruning matches brute force");
    auto permuted = depthGrid;
    for (int row = 0; row < 50; ++row)
        for (int col = 0; col < Config::Columns; ++col)
            permuted[row * Config::Columns + col].position =
                depthGrid[row * Config::Columns + (Config::Columns - 1 - col)].position;
    require(Collision::Check(permuted, permuted).separationCertified,
            "x-order certificate accepts a safely permuted persistent-ID row");
    require(!Collision::CheckAllPairs(permuted, permuted).hasCollision,
            "permuted row certificate matches all pairs");
    Transition::Prepare();
    std::vector<Transition::PlanInfo> firstPlans;
    for (int scene = 0; scene < Config::SceneCount; ++scene)
        firstPlans.push_back(Transition::GetPlan(ShowPlan::Scene(scene)));
    Transition::Prepare();
    std::ostringstream planSummary;
    for (int scene = 0; scene < Config::SceneCount; ++scene)
    {
        auto goal = ShowPlan::Scene(scene);
        const auto &plan = Transition::GetPlan(goal);
        require(plan.assignments.size() == Config::DroneCount, "assignment count");
        require(plan.assignmentCost <= plan.identityCost + 1e-3,
                "minimum-cost matching no worse than index binding");
        std::vector<bool> used(Config::DroneCount, false);
        auto native = Formation::Create(goal);
        auto nativeArrival = SceneMotion::Apply(goal, native, 0, ShowPlan::HoldDuration(goal));
        const auto &target = Transition::GetArrivalPose(goal);
        const auto &source = Transition::GetSourcePose(goal);
        for (int i = 0; i < Config::DroneCount; ++i)
        {
            const auto &entry = plan.assignments[i];
            const auto &old = firstPlans[scene].assignments[i];
            bool valid = entry.targetIndex >= 0 && entry.targetIndex < Config::DroneCount;
            require(entry.droneId == i && valid, "persistent ID and target index");
            if (!valid)
                return 1;
            require(!used[entry.targetIndex], "target assigned exactly once");
            used[entry.targetIndex] = true;
            require(entry.targetIndex / Config::Columns == i / Config::Columns,
                    "assignment retains row identity");
            require(entry.targetIndex == old.targetIndex && entry.channel == old.channel &&
                        entry.moveStage == old.moveStage,
                    "deterministic assignment and conflict coloring");
            require(entry.channel >= 0 && entry.channel < plan.channelCount,
                    "routing channel range");
            require(sameXY(target[i].position, nativeArrival[entry.targetIndex].position) &&
                        target[i].group == native[entry.targetIndex].group && target[i].id == i,
                    "arrival pose matches assigned native arrival target");
        }
        const auto &timing = ShowPlan::Timing(goal);
        require(int(timing.stages.size()) == plan.stageCount,
                "timetable stage count matches formation stages");
        require(plan.channelCount == 1 && plan.maxAbsDepth <= 61.25 + 1e-8,
                "parallel plan does not expand the basic depth rows");
        require(plan.peakSpeed <= Config::MaxTransitionSpeed + 1e-8 &&
                    plan.peakAcceleration <= Config::MaxTransitionAcceleration + 1e-8,
                "parallel transition obeys configured animation speed/acceleration limits");
        require(plan.motionSpeedBound <= Config::MaxDroneSpeed + 1e-7 &&
                    plan.motionAccelerationBound <= Config::MaxDroneAcceleration + 1e-7,
                "every in-scene spline satisfies continuous velocity and acceleration bounds");
        auto moving = Transition::Evaluate((timing.moveStart + timing.moveEnd) * .5);
        int movers = 0;
        for (int i = 0; i < Config::DroneCount; ++i)
        {
            Vec3 expected{(source[i].position.x + target[i].position.x) * .5,
                          (source[i].position.y + target[i].position.y) * .5, source[i].position.z};
            require(sameXY(moving[i].position, expected) &&
                        std::abs(moving[i].position.z - expected.z) < 1e-8,
                    "all groups share the same simultaneous movement progress");
            require(moving[i].light.brightness == 0, "all moving drones are dark");
            if (!sameXY(source[i].position, moving[i].position))
                ++movers;
        }
        require(movers > 100, "parallel movement changes the formation");
        require(!Collision::CheckAllPairs(source, target).hasCollision,
                "entire parallel route passes exact all-pairs continuous clearance");
        auto assigned = native;
        for (int i = 0; i < Config::DroneCount; ++i)
        {
            assigned[i] = native[plan.assignments[i].targetIndex];
            assigned[i].id = i;
        }
        for (int stage = 1; stage <= plan.stageCount; ++stage)
        {
            const auto &window = timing.stages[stage - 1];
            double seconds = (window.start + window.end) * .5;
            auto middle = Transition::Evaluate(seconds);
            auto unlitMotion = SceneMotion::Apply(
                goal, assigned, seconds - ShowPlan::HoldStart(goal), ShowPlan::HoldDuration(goal));
            require(Transition::StageAt(goal, seconds) == stage,
                    "HUD identifies the current light reveal stage");
            for (int i = 0; i < Config::DroneCount; ++i)
            {
                int own = plan.assignments[i].moveStage;
                require(sameXY(middle[i].position, unlitMotion[i].position),
                        "light reveal does not change physical scene motion");
                if (own > stage)
                    require(middle[i].light.brightness == 0,
                            "later lighting groups stay dark after arriving");
                else if (unlitMotion[i].light.brightness > 0)
                {
                    double ratio = middle[i].light.brightness / unlitMotion[i].light.brightness;
                    require(std::abs(ratio - (own == stage ? .5 : 1.0)) < 1e-5,
                            "current light group fades in; completed light groups stay on");
                }
            }
        }
        planSummary << ShowPlan::Name(goal) << ": stages=" << plan.stageCount
                    << ", depth channels=" << plan.channelCount
                    << ", mean XY distance=" << plan.meanDistance
                    << "m (index=" << plan.identityMeanDistance
                    << "m), max |z|=" << plan.maxAbsDepth << "m\n";
        std::cout << "Prepared " << ShowPlan::Name(goal) << ": " << plan.stageCount << " stages, "
                  << plan.channelCount << " depth channels\n"
                  << std::flush;
    }
    require(Transition::SaveAssignments("transition_assignments.csv"), "export cached assignments");
    require(Transition::SaveTimings("transition_timings.csv"),
            "export transition timing/limit table");
    // Intra-scene behavior checks: independent visible effects, fixed anchors and seams.
    auto waveStart = Transition::GetArrivalPose(ShowPlan::Waves);
    auto waveMotion = Transition::Evaluate(Transition::TimeForMotion(ShowPlan::Waves, .75));
    int flowing = 0, flapping = 0;
    for (int i = 0; i < Config::DroneCount; ++i)
    {
        if (waveStart[i].group == DroneGroup::WAVE_LINE &&
            !sameXY(waveStart[i].position, waveMotion[i].position))
            ++flowing;
        if ((waveStart[i].motion.part == MotionPart::GULL_LEFT_WING ||
             waveStart[i].motion.part == MotionPart::GULL_RIGHT_WING) &&
            std::abs(waveStart[i].position.y - waveMotion[i].position.y) > 1)
            ++flapping;
    }
    require(flowing > 100 && flapping > 50, "wave phase flow and gull wing movement both occur");
    auto bugiStart = Transition::GetArrivalPose(ShowPlan::Bugi);
    auto bugiMotion = Transition::Evaluate(
        Transition::TimeForMotion(ShowPlan::Bugi, Config::BugiWavePeriod * .5));
    int greeting = 0;
    for (int i = 0; i < Config::DroneCount; ++i)
    {
        auto part = bugiStart[i].motion.part;
        if (part == MotionPart::BUGI_LEFT_ARM || part == MotionPart::BUGI_RIGHT_ARM)
        {
            if (!sameXY(bugiStart[i].position, bugiMotion[i].position))
                ++greeting;
        }
        else if (bugiStart[i].group != DroneGroup::IDLE)
            require(sameXY(bugiStart[i].position, bugiMotion[i].position),
                    "Bugi body, face, glasses and shoes remain anchored");
    }
    require(greeting > 50, "Bugi arms perform a greeting");
    const auto &shipStart = Transition::GetArrivalPose(ShowPlan::Ship);
    const auto &shipEnd = Transition::GetDeparturePose(ShowPlan::Ship);
    auto shipMiddle = Transition::Evaluate(
        (ShowPlan::HoldStart(ShowPlan::Ship) + ShowPlan::HoldEnd(ShowPlan::Ship)) * .5);
    for (int i = 0; i < Config::DroneCount; ++i)
    {
        require(std::abs(shipEnd[i].position.x - shipStart[i].position.x -
                         Config::ShipTravelDistance) < 1e-8,
                "whole ship cruises to its final horizontal position");
        require(shipMiddle[i].position.x > shipStart[i].position.x &&
                    shipMiddle[i].position.x < shipEnd[i].position.x,
                "ship horizontal motion progresses smoothly");
    }
    std::ofstream seams("motion_seams.csv");
    seams << "scene,boundary_seconds,max_xy_delta_at_10us_m,max_xy_delta_at_1ms_m\n";
    for (int scene = 0; scene < Config::SceneCount; ++scene)
        for (double boundary : {ShowPlan::HoldStart(ShowPlan::Scene(scene)),
                                ShowPlan::HoldEnd(ShowPlan::Scene(scene))})
        {
            if (boundary <= 0 || boundary >= ShowPlan::Duration())
                continue;
            auto before = Transition::Evaluate(boundary - 1e-5),
                 after = Transition::Evaluate(boundary + 1e-5);
            auto coarseBefore = Transition::Evaluate(boundary - 1e-3),
                 coarseAfter = Transition::Evaluate(boundary + 1e-3);
            double maxFine = 0, maxCoarse = 0;
            for (int i = 0; i < Config::DroneCount; ++i)
            {
                double dx = before[i].position.x - after[i].position.x,
                       dy = before[i].position.y - after[i].position.y;
                double cx = coarseBefore[i].position.x - coarseAfter[i].position.x,
                       cy = coarseBefore[i].position.y - coarseAfter[i].position.y;
                double fine = std::sqrt(dx * dx + dy * dy), coarse = std::sqrt(cx * cx + cy * cy);
                maxFine = std::max(maxFine, fine);
                maxCoarse = std::max(maxCoarse, coarse);
                // Adjacent times need not be identical: require error to converge to zero
                // as the sampling interval shrinks, and reject visible position jumps.
                require(fine < 1e-4 && fine <= coarse * .02 + 1e-9,
                        "scene motion and group route join continuously");
            }
            seams << scene << ',' << boundary << ',' << maxFine << ',' << maxCoarse << '\n';
        }
    double finaleStart = ShowPlan::HoldStart(ShowPlan::Finale);
    std::ofstream fireworkSeams("firework_seams.csv");
    fireworkSeams << "show_time,max_gap_at_20us_m,max_speed_mps,max_acceleration_mps2\n";
    for (int burstIndex = 0; burstIndex < 3; ++burstIndex)
        for (double offset : {0.0, Config::FireworkRiseSeconds,
                              Config::FireworkRiseSeconds + Config::FireworkExpandSeconds})
        {
            double t = Transition::TimeForMotion(ShowPlan::Finale,
                                                 Config::FireworkFirstDelay +
                                                     burstIndex * Config::FireworkStagger + offset);
            const double h = .001;
            auto a = Transition::Evaluate(t - h), b = Transition::Evaluate(t),
                 c = Transition::Evaluate(t + h);
            auto tinyA = Transition::Evaluate(t - 1e-5), tinyB = Transition::Evaluate(t + 1e-5);
            double gap = 0, speed = 0, acc = 0;
            for (int i = 0; i < Config::DroneCount; ++i)
            {
                auto p = a[i].position, q = b[i].position, r = c[i].position;
                double vx = (r.x - p.x) / (2 * h), vy = (r.y - p.y) / (2 * h),
                       vz = (r.z - p.z) / (2 * h);
                double ax = (r.x - 2 * q.x + p.x) / (h * h), ay = (r.y - 2 * q.y + p.y) / (h * h),
                       az = (r.z - 2 * q.z + p.z) / (h * h);
                double dx = tinyA[i].position.x - tinyB[i].position.x,
                       dy = tinyA[i].position.y - tinyB[i].position.y,
                       dz = tinyA[i].position.z - tinyB[i].position.z;
                gap = std::max(gap, std::sqrt(dx * dx + dy * dy + dz * dz));
                speed = std::max(speed, std::sqrt(vx * vx + vy * vy + vz * vz));
                acc = std::max(acc, std::sqrt(ax * ax + ay * ay + az * az));
            }
            require(
                gap <= Config::MaxDroneSpeed * 2e-5 + 1e-6 &&
                    speed <= Config::MaxDroneSpeed + 1e-3 &&
                    acc <= Config::MaxDroneAcceleration + .05,
                "firework launch/rise/burst boundaries have no position jump and respect limits");
            fireworkSeams << t << ',' << gap << ',' << speed << ',' << acc << '\n';
        }
    auto launch = Transition::Evaluate(finaleStart);
    auto rise = Transition::Evaluate(Transition::TimeForMotion(
        ShowPlan::Finale, Config::FireworkFirstDelay + Config::FireworkRiseSeconds * .5));
    auto burst = Transition::Evaluate(Transition::TimeForMotion(
        ShowPlan::Finale, Config::FireworkFirstDelay + Config::FireworkRiseSeconds +
                              Config::FireworkExpandSeconds + .1));
    auto fall = Transition::Evaluate(Transition::TimeForMotion(
        ShowPlan::Finale, Config::FireworkFirstDelay + Config::FireworkRiseSeconds +
                              Config::FireworkExpandSeconds + Config::FireworkHoldSeconds +
                              Config::FireworkFallSeconds * .8));
    auto ending = Transition::Evaluate(ShowPlan::Duration());
    auto stats = [](const DroneFleet &f, MotionPart part, bool coreOnly)
    {
        std::vector<double> out(5, 0);
        double sx = 0, sy = 0, square = 0;
        for (const auto &d : f)
            if (d.motion.part == part && (!coreOnly || d.motion.trail))
            {
                ++out[0];
                sx += d.position.x;
                sy += d.position.y;
                square += d.position.x * d.position.x + d.position.y * d.position.y;
                if (d.light.brightness > .01f)
                    ++out[1];
            }
        if (out[0] > 0)
        {
            out[2] = sy / out[0];
            out[3] = square / out[0] - (sx * sx + sy * sy) / (out[0] * out[0]);
        }
        return out;
    };
    auto homeCore = stats(launch, MotionPart::FIREWORK_1, true),
         risingCore = stats(rise, MotionPart::FIREWORK_1, true);
    require(homeCore[0] > 0 && homeCore[1] == 0 && risingCore[1] > 0 &&
                risingCore[2] > homeCore[2] + 10,
            "a visible firework trail ascends from the launch pad");
    require(stats(rise, MotionPart::FIREWORK_2, false)[1] == 0 &&
                stats(rise, MotionPart::FIREWORK_3, false)[1] == 0,
            "later fireworks wait dark for their staggered launches");
    auto compact = stats(rise, MotionPart::FIREWORK_1, false),
         expanded = stats(burst, MotionPart::FIREWORK_1, false);
    require(expanded[1] > risingCore[1] && expanded[3] > compact[3] + 1,
            "firework spreads spatially into illuminated rays");
    require(stats(fall, MotionPart::FIREWORK_1, false)[2] < expanded[2] - 1,
            "burst particles droop during the falling phase");
    auto wordReady = Transition::Evaluate(ShowPlan::Timing(ShowPlan::Finale).stages[0].end);
    for (int i = 0; i < Config::DroneCount; ++i)
    {
        if (launch[i].group == DroneGroup::TEXT)
        {
            require(sameXY(launch[i].position, burst[i].position) &&
                        sameXY(launch[i].position, fall[i].position),
                    "BUSAN text remains fixed during fireworks");
            require(wordReady[i].light.brightness > 0, "BUSAN lights up before the launches");
        }
        require(ending[i].light.brightness < 1e-6f,
                "finale fades all lights out at the computed ending");
    }

    std::ostringstream formationSummary;
    const std::vector<std::vector<DroneGroup>> expectedGroups = {
        {DroneGroup::WAVE_LINE, DroneGroup::SPRAY, DroneGroup::GULL},
        {DroneGroup::BUGI_OUTLINE, DroneGroup::BUGI_FACE, DroneGroup::BUGI_DETAIL},
        {DroneGroup::HULL, DroneGroup::CABIN, DroneGroup::BOX_1, DroneGroup::BOX_2,
         DroneGroup::BOX_3},
        {DroneGroup::PIER, DroneGroup::DECK_LOW, DroneGroup::DECK_UP, DroneGroup::CABLE},
        {DroneGroup::BASE, DroneGroup::SIDE, DroneGroup::ROOF},
        {DroneGroup::TEXT, DroneGroup::FIREWORK}};
    for (int scene = 0; scene < Config::SceneCount; ++scene)
    {
        auto f = Formation::Create(ShowPlan::Scene(scene));
        require(f.size() == Config::DroneCount, "formation count");
        std::vector<int> counts(int(DroneGroup::FIREWORK) + 1, 0);
        int lit = 0;
        for (int i = 0; i < int(f.size()); ++i)
        {
            const auto &d = f[i];
            bool validGroup = int(d.group) >= 0 && int(d.group) <= int(DroneGroup::FIREWORK);
            require(d.id == i && validGroup, "formation IDs and group range");
            require(std::isfinite(d.position.x) && std::isfinite(d.position.y) &&
                        std::isfinite(d.position.z),
                    "finite formation coordinates");
            if (d.light.brightness > 0)
            {
                ++lit;
                if (validGroup)
                    ++counts[int(d.group)];
                require(d.group != DroneGroup::IDLE && d.stage >= 1 && d.stage <= 4,
                        "visible drone has group and formation stage");
                require(std::abs(d.position.x) < 165 && d.position.y > 9 && d.position.y < 166,
                        "visible formation fits common front camera below HUD");
            }
            else
                require(d.group == DroneGroup::IDLE && d.stage == 0, "dark reserve metadata");
        }
        if (scene == ShowPlan::Waves)
        {
            int left = 0, right = 0;
            for (const auto &d : f)
            {
                if (d.motion.part == MotionPart::GULL_LEFT_WING)
                    ++left;
                if (d.motion.part == MotionPart::GULL_RIGHT_WING)
                    ++right;
            }
            require(left > 0 && right > 0, "both gull wings have motion tags");
        }
        if (scene == ShowPlan::Bugi)
        {
            int left = 0, right = 0;
            for (const auto &d : f)
            {
                if (d.motion.part == MotionPart::BUGI_LEFT_ARM)
                    ++left;
                if (d.motion.part == MotionPart::BUGI_RIGHT_ARM)
                    ++right;
            }
            require(left > 0 && right > 0, "both greeting arms have motion tags");
        }
        if (scene == ShowPlan::Finale)
            for (auto part :
                 {MotionPart::FIREWORK_1, MotionPart::FIREWORK_2, MotionPart::FIREWORK_3})
            {
                int particles = 0, trails = 0;
                for (const auto &d : f)
                    if (d.motion.part == part)
                    {
                        ++particles;
                        if (d.motion.trail)
                            ++trails;
                    }
                require(particles > 0 && trails > 0 && trails <= 50,
                        "each burst has particles and per-row launch trail points");
            }
        for (auto group : expectedGroups[scene])
            require(counts[int(group)] > 0, "required scene component is represented");
        formationSummary << ShowPlan::Name(ShowPlan::Scene(scene)) << ": " << lit << " lit / "
                         << f.size() << " total; groups";
        for (int g = 1; g < int(counts.size()); ++g)
            if (counts[g])
                formationSummary << " " << g << "=" << counts[g];
        formationSummary << "\n";
        auto brute = Collision::CheckAllPairs(f, f);
        require(!brute.hasCollision, "formation spacing");
    }
    double sumMs = 0, maxMs = 0;
    double referenceSumMs = 0;
    int certifiedIntervals = 0, columnIntervals = 0, rowIntervals = 0;
    int maxPairs = 0;
    unsigned long long collisionPairIntervals = 0;
    int collidingIntervals = 0;
    const int totalSteps = int(std::llround(ShowPlan::Duration() / Config::FixedTimeStep));
    auto current = Transition::Evaluate(0);
    auto previousPosition = current;
    double measuredMaxSpeed = 0, measuredMaxAcceleration = 0;
    for (int step = 0; step < totalSteps; ++step)
    {
        double t = (step + 1) * Config::FixedTimeStep;
        auto next = Transition::Evaluate(t);
        // IDs persist while per-row depth bands expand and return. Compare every
        // actual linear time step against the independent swept-grid implementation.
        const double depthDone = Config::IntroHoldDuration + Config::IntroDepthDuration;
        for (int i = 0; i < Config::DroneCount; ++i)
        {
            require(current[i].id == i && next[i].id == i, "runtime persistent ID order");
            if (t <= depthDone + 1e-10)
                require(sameXY(current[i].position, next[i].position),
                        "intro depth assembly keeps square XY");
        }
        if (step * Config::FixedTimeStep >= depthDone - 1e-10)
            require(separatedRows(current) && separatedRows(next),
                    "routing row depth bands remain separated");
        for (int i = 0; i < Config::DroneCount; ++i)
        {
            auto p = previousPosition[i].position, c = current[i].position, n = next[i].position;
            double dt = Config::FixedTimeStep;
            double vx = (n.x - c.x) / dt, vy = (n.y - c.y) / dt, vz = (n.z - c.z) / dt;
            double ax = (n.x - 2 * c.x + p.x) / (dt * dt), ay = (n.y - 2 * c.y + p.y) / (dt * dt),
                   az = (n.z - 2 * c.z + p.z) / (dt * dt);
            double speed = std::sqrt(vx * vx + vy * vy + vz * vz),
                   acceleration = std::sqrt(ax * ax + ay * ay + az * az);
            measuredMaxSpeed = std::max(measuredMaxSpeed, speed);
            measuredMaxAcceleration = std::max(measuredMaxAcceleration, acceleration);
            require(speed <= Config::MaxDroneSpeed + 1e-3 &&
                        acceleration <= Config::MaxDroneAcceleration + 1e-3,
                    "whole-show speed and acceleration bounds including unlit drones");
        }
        previousPosition = current;
        auto result = Collision::Check(current, next);
        auto reference = Collision::CheckGrid(current, next);
        require(keys(result) == keys(reference), "fast path vs original swept-grid pair set");
        if (result.separationCertified)
            ++certifiedIntervals;
        if (result.columnPruned)
            ++columnIntervals;
        if (result.rowPruned)
            ++rowIntervals;
        referenceSumMs += reference.elapsedMs;
        collisionPairIntervals += result.pairs.size();
        if (result.hasCollision)
            ++collidingIntervals;
        require(!result.hasCollision, "full-show continuous collision check");
        sumMs += result.elapsedMs;
        maxMs = std::max(maxMs, result.elapsedMs);
        maxPairs = std::max(maxPairs, result.checkedPairCount);
        current = std::move(next);
        if ((step + 1) % 900 == 0)
            std::cout << "Verified " << (step + 1) / 60 << " / " << ShowPlan::Duration()
                      << " seconds\n"
                      << std::flush;
    }
    report << (pass ? "PASS" : "FAIL") << "\nAssertions: " << checks
           << "\nDrones: 2500\nIntervals: " << totalSteps
           << " x 1/60 s\nShow duration: " << ShowPlan::Duration()
           << " s\nViolating pairs: " << collisionPairIntervals
           << "\nColliding intervals: " << collidingIntervals
           << "\nRequired minimum distance: 2 m; parallel ordered routes use fixed depth rows"
              "\nMean safety check: "
           << sumMs / totalSteps << " ms\nMax safety check: " << maxMs
           << " ms\nCertified intervals: " << certifiedIntervals
           << "\nColumn-pruned intervals: " << columnIntervals
           << "\nRow-pruned intervals: " << rowIntervals
           << "\nReference swept-grid mean ms: " << referenceSumMs / totalSteps
           << "\nMax candidates: " << maxPairs << "\nMeasured maximum speed: " << measuredMaxSpeed
           << " m/s\nMeasured maximum acceleration: " << measuredMaxAcceleration
           << " m/s^2\nSpeed limit: " << Config::MaxDroneSpeed
           << " m/s\nAcceleration limit: " << Config::MaxDroneAcceleration
           << " m/s^2\nScope: all 2500 IDs including unlit drones, all transitions and in-scene "
              "motions.\n";
    report << "\nFormation groups (numeric DroneGroup values):\n"
           << formationSummary.str() << "\nCached group transition plans:\n"
           << planSummary.str() << "Assignments exported to transition_assignments.csv\n";
    std::cout << (pass ? "PASS" : "FAIL") << " - validation.txt | mean check " << sumMs / totalSteps
              << " ms\n";
    return pass ? 0 : 1;
}
} // namespace Tests
