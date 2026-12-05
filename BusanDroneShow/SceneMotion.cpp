#include "SceneMotion.h"
#include "Config.h"
#include <algorithm>
#include <cmath>
#include <limits>
#include <stdexcept>

namespace
{
const double PI = 3.141592653589793;
double clamp(double x)
{
    return std::max(0.0, std::min(1.0, x));
}
double smooth(double x)
{
    x = clamp(x);
    return x * x * (3 - 2 * x);
}
double envelope(double t, double duration)
{
    double edge = std::min(Config::MotionEaseSeconds, duration * .5);
    return smooth(t / edge) * smooth((duration - t) / edge);
}
bool arm(MotionPart p)
{
    return p == MotionPart::BUGI_LEFT_ARM || p == MotionPart::BUGI_RIGHT_ARM;
}
int burstIndex(MotionPart p)
{
    return p == MotionPart::FIREWORK_1   ? 0
           : p == MotionPart::FIREWORK_2 ? 1
           : p == MotionPart::FIREWORK_3 ? 2
                                         : -1;
}
// Fixed visible anchors (body/face or BUSAN text) stay exactly in place. Other
// x coordinates are fitted between anchors with the same minimum row spacing.
// This retains the existing depth-lane guarantee while an arm rotates or a burst expands.
void keepSpacing(const DroneFleet &base, DroneFleet &out, ShowPlan::Scene scene)
{
    const int n = Config::Columns, rows = int(base.size()) / n;
    const double gap = Config::TrackSpacing;
    struct Block
    {
        double sum;
        int first, last, count;
    };
    for (int row = 0; row < rows; ++row)
    {
        std::vector<int> order;
        for (int col = 0; col < n; ++col)
            order.push_back(row * n + col);
        std::sort(order.begin(), order.end(),
                  [&](int a, int b) { return base[a].position.x < base[b].position.x; });
        auto fixed = [&](int rank)
        {
            const auto &d = base[order[rank]];
            return scene == ShowPlan::Finale ? d.group == DroneGroup::TEXT
                                             : d.group != DroneGroup::IDLE && !arm(d.motion.part);
        };
        int begin = 0;
        double lower = -std::numeric_limits<double>::infinity();
        for (int anchor = 0; anchor <= n; ++anchor)
        {
            if (anchor < n && !fixed(anchor))
                continue;
            double upper = anchor < n ? base[order[anchor]].position.x - anchor * gap
                                      : std::numeric_limits<double>::infinity();
            std::vector<Block> blocks;
            for (int rank = begin; rank < anchor; ++rank)
            {
                blocks.push_back({out[order[rank]].position.x - rank * gap, rank, rank, 1});
                while (blocks.size() > 1)
                {
                    auto &a = blocks[blocks.size() - 2];
                    auto &b = blocks.back();
                    if (a.sum / a.count <= b.sum / b.count)
                        break;
                    a.sum += b.sum;
                    a.last = b.last;
                    a.count += b.count;
                    blocks.pop_back();
                }
            }
            for (auto block : blocks)
            {
                double value = std::max(lower, std::min(upper, block.sum / block.count));
                for (int rank = block.first; rank <= block.last; ++rank)
                    out[order[rank]].position.x = value + rank * gap;
            }
            if (anchor < n)
                out[order[anchor]].position.x = base[order[anchor]].position.x;
            lower = upper;
            begin = anchor + 1;
        }
    }
}
void firework(DroneState &d, const DroneState &base, double clock)
{
    int index = burstIndex(base.motion.part);
    if (index < 0)
        throw std::logic_error("Firework drone has no burst index");
    double age = clock - Config::FireworkFirstDelay - index * Config::FireworkStagger;
    double dx = base.position.x - base.motion.pivot.x, dy = base.position.y - base.motion.pivot.y;
    double radius = std::max(1e-6, base.motion.radius);
    double rho = clamp(std::sqrt(dx * dx + dy * dy) / radius);
    double scale = Config::FireworkLaunchSpread;
    double center = Config::FireworkLaunchHeight, tail = 0, drop = 0, alpha = 0;
    if (age >= 0 && age < Config::FireworkRiseSeconds)
    {
        double u = smooth(age / Config::FireworkRiseSeconds);
        center += (base.motion.pivot.y - Config::FireworkLaunchHeight) * u;
        if (base.motion.trail)
        {
            tail = Config::FireworkTrailLength * base.motion.phase * smooth(age / .35);
            alpha = .9 * smooth(age / .20);
        }
    }
    else if (age >= Config::FireworkRiseSeconds &&
             age < Config::FireworkRiseSeconds + Config::FireworkExpandSeconds)
    {
        double u = clamp((age - Config::FireworkRiseSeconds) / Config::FireworkExpandSeconds),
               q = smooth(u);
        center = base.motion.pivot.y;
        scale += (1 - scale) * q;
        if (base.motion.trail)
            tail = Config::FireworkTrailLength * base.motion.phase * (1 - q);
        alpha = (base.motion.trail ? .9 + .1 * q : clamp(u * 1.35 - rho * .35)) *
                (1 + .22 * std::sin(PI * u));
    }
    else if (age >= Config::FireworkRiseSeconds + Config::FireworkExpandSeconds)
    {
        double after = age - Config::FireworkRiseSeconds - Config::FireworkExpandSeconds;
        double fall = smooth((after - Config::FireworkHoldSeconds) / Config::FireworkFallSeconds);
        center = base.motion.pivot.y;
        scale = 1;
        drop = Config::FireworkFallDistance * fall * (.35 + .65 * rho * rho);
        double fadeStart =
            Config::FireworkHoldSeconds + Config::FireworkFallSeconds - Config::FireworkFadeSeconds;
        alpha = 1 - smooth((after - fadeStart) / Config::FireworkFadeSeconds);
    }
    d.position.x = base.motion.pivot.x + dx * scale;
    d.position.y = center + dy * scale - tail - drop;
    d.light.brightness = float(base.light.brightness * alpha);
}
} // namespace
namespace SceneMotion
{
static DroneFleet referencePose(ShowPlan::Scene scene, const DroneFleet &base, double elapsed,
                                double duration)
{
    if (base.size() != Config::DroneCount || duration <= 0)
        throw std::invalid_argument("Invalid scene motion input");
    if (scene == ShowPlan::Bridge || scene == ShowPlan::Cinema)
        return base;
    double t = std::max(0.0, std::min(duration, elapsed)), weight = envelope(t, duration);
    DroneFleet out = base;
    for (int i = 0; i < int(out.size()); ++i)
    {
        const auto &a = base[i];
        auto &d = out[i];
        if (scene == ShowPlan::Waves)
        {
            if (a.group == DroneGroup::WAVE_LINE || a.group == DroneGroup::SPRAY)
            {
                double amplitude =
                    a.group == DroneGroup::SPRAY ? Config::SprayAmplitude : Config::WaveAmplitude;
                double phase =
                    2 * PI * (a.position.x / Config::WaveLength - t / Config::WavePeriod);
                d.position.y += amplitude * weight * std::sin(phase);
            }
            if (a.group == DroneGroup::GULL)
            {
                double bob = Config::GullBobAmplitude * weight *
                             std::sin(2 * PI * t / Config::GullFlapPeriod);
                if (a.motion.part == MotionPart::GULL_LEFT_WING ||
                    a.motion.part == MotionPart::GULL_RIGHT_WING)
                {
                    double fold = 1 - Config::GullWingClosing * weight *
                                          (.5 - .5 * std::cos(2 * PI * t / Config::GullFlapPeriod));
                    d.position.y = a.motion.pivot.y + (a.position.y - a.motion.pivot.y) * fold;
                }
                d.position.y += bob;
            }
        }
        if (scene == ShowPlan::Bugi && arm(a.motion.part))
        {
            double degrees = a.motion.part == MotionPart::BUGI_RIGHT_ARM
                                 ? Config::BugiRightArmDegrees
                                 : -Config::BugiLeftArmDegrees;
            double angle = degrees * PI / 180 * weight *
                           (.5 - .5 * std::cos(2 * PI * t / Config::BugiWavePeriod));
            double x = a.position.x - a.motion.pivot.x, y = a.position.y - a.motion.pivot.y;
            d.position.x = a.motion.pivot.x + x * std::cos(angle) - y * std::sin(angle);
            d.position.y = a.motion.pivot.y + x * std::sin(angle) + y * std::cos(angle);
        }
        if (scene == ShowPlan::Ship)
        {
            d.position.x += Config::ShipTravelDistance * smooth(t / duration);
            d.position.y +=
                Config::ShipBobAmplitude * weight * std::sin(2 * PI * t / Config::ShipBobPeriod);
        }
        if (scene == ShowPlan::Finale)
        {
            double clock = t * Config::FinaleMotionReference / duration;
            if (a.group == DroneGroup::FIREWORK)
                firework(d, a, clock);
            if (a.group == DroneGroup::TEXT)
            {
                double fade =
                    1 - smooth((clock - Config::FinaleTextFadeStart) /
                               (Config::FinaleMotionReference - Config::FinaleTextFadeStart));
                d.light.brightness = float(a.light.brightness * fade);
            }
        }
    }
    if (scene == ShowPlan::Bugi || scene == ShowPlan::Finale)
        keepSpacing(base, out, scene);
    return out;
}
namespace
{
double length(Vec3 p)
{
    return std::sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
}
Vec3 delta(Vec3 a, Vec3 b)
{
    return {a.x - b.x, a.y - b.y, a.z - b.z};
}
std::vector<Vec3> positions(const DroneFleet &fleet)
{
    std::vector<Vec3> out;
    out.reserve(fleet.size());
    for (const auto &d : fleet)
        out.push_back(d.position);
    return out;
}
} // namespace
Plan Build(ShowPlan::Scene scene, const DroneFleet &base, double referenceDuration)
{
    if (base.size() != Config::DroneCount || referenceDuration <= 0)
        throw std::invalid_argument("Invalid motion-plan input");
    Plan plan;
    plan.scene = scene;
    plan.base = base;
    plan.referenceDuration = referenceDuration;
    if (scene == ShowPlan::Bridge || scene == ShowPlan::Cinema)
    {
        plan.controls.assign(4, positions(base));
        plan.referenceStep = referenceDuration;
        plan.duration = referenceDuration;
        return plan;
    }
    int samples = int(std::ceil(referenceDuration / Config::MotionSampleSeconds));
    plan.referenceStep = referenceDuration / samples;
    auto first = positions(referencePose(scene, base, 0, referenceDuration));
    plan.controls.push_back(first);
    plan.controls.push_back(first);
    for (int j = 0; j <= samples; ++j)
        plan.controls.push_back(
            positions(referencePose(scene, base, j * plan.referenceStep, referenceDuration)));
    auto last = plan.controls.back();
    plan.controls.push_back(last);
    plan.controls.push_back(last);
    double maxDifference = 0, maxSecondDifference = 0;
    for (int j = 1; j < int(plan.controls.size()); ++j)
        for (int i = 0; i < Config::DroneCount; ++i)
        {
            Vec3 d = delta(plan.controls[j][i], plan.controls[j - 1][i]);
            maxDifference = std::max(maxDifference, length(d));
            if (j >= 2)
            {
                Vec3 old = delta(plan.controls[j - 1][i], plan.controls[j - 2][i]);
                maxSecondDifference = std::max(maxSecondDifference, length(delta(d, old)));
            }
        }
    // Cubic B-spline velocity is a convex combination of first differences / h;
    // acceleration is a convex combination of second differences / h^2.
    double h = std::max(plan.referenceStep,
                        std::max(maxDifference / Config::MaxDroneSpeed,
                                 std::sqrt(maxSecondDifference / Config::MaxDroneAcceleration))) *
               1.001;
    int segments = int(plan.controls.size()) - 3;
    plan.duration = std::ceil(h * segments / Config::FixedTimeStep) * Config::FixedTimeStep;
    h = plan.duration / segments;
    plan.speedBound = maxDifference / h;
    plan.accelerationBound = maxSecondDifference / (h * h);
    return plan;
}
void Remap(Plan &plan, const std::vector<int> &slots)
{
    if (slots.size() != plan.base.size())
        throw std::invalid_argument("Motion remap size");
    auto base = plan.base;
    for (int i = 0; i < int(slots.size()); ++i)
    {
        plan.base[i] = base[slots[i]];
        plan.base[i].id = i;
    }
    for (auto &frame : plan.controls)
    {
        auto native = frame;
        for (int i = 0; i < int(slots.size()); ++i)
            frame[i] = native[slots[i]];
    }
}
DroneFleet Evaluate(const Plan &plan, double elapsed)
{
    double fraction = clamp(elapsed / plan.duration);
    int segments = int(plan.controls.size()) - 3;
    double phase = fraction * segments;
    int segment = std::min(segments - 1, int(phase));
    double u = phase - segment, v = 1 - u;
    double weights[4] = {v * v * v / 6, (3 * u * u * u - 6 * u * u + 4) / 6,
                         (-3 * u * u * u + 3 * u * u + 3 * u + 1) / 6, u * u * u / 6};
    double referenceTime =
        std::max(0.0, std::min(plan.referenceDuration, (phase - 1) * plan.referenceStep));
    // Static holds use their own clock; their four controls are identical.
    if (plan.scene == ShowPlan::Bridge || plan.scene == ShowPlan::Cinema)
        referenceTime = fraction * plan.referenceDuration;
    auto out = plan.base;
    for (int i = 0; i < int(out.size()); ++i)
    {
        auto &d = out[i];
        if (plan.scene == ShowPlan::Finale)
        {
            double clock = referenceTime * Config::FinaleMotionReference / plan.referenceDuration;
            if (d.group == DroneGroup::FIREWORK)
                firework(d, plan.base[i], clock);
            if (d.group == DroneGroup::TEXT)
                d.light.brightness *= float(
                    1 - smooth((clock - Config::FinaleTextFadeStart) /
                               (Config::FinaleMotionReference - Config::FinaleTextFadeStart)));
        }
        d.position = {0, 0, 0};
        for (int k = 0; k < 4; ++k)
        {
            const auto &p = plan.controls[segment + k][i];
            d.position.x += weights[k] * p.x;
            d.position.y += weights[k] * p.y;
            d.position.z += weights[k] * p.z;
        }
    }
    return out;
}
double TimeForReference(const Plan &plan, double seconds)
{
    if (seconds <= 0)
        return 0;
    if (seconds >= plan.referenceDuration)
        return plan.duration;
    if (plan.scene == ShowPlan::Bridge || plan.scene == ShowPlan::Cinema)
        return seconds * plan.duration / plan.referenceDuration;
    return (seconds / plan.referenceStep + 1) * plan.duration / (plan.controls.size() - 3);
}
DroneFleet Apply(ShowPlan::Scene scene, const DroneFleet &base, double elapsed, double duration)
{
    auto plan = Build(scene, base, ShowPlan::ReferenceHoldDuration(scene));
    if (duration + 1e-6 < plan.duration)
        throw std::logic_error("Motion duration is below certified minimum");
    return Evaluate(plan, elapsed * plan.duration / duration);
}
const char *Label(ShowPlan::Scene scene)
{
    switch (scene)
    {
    case ShowPlan::Waves:
        return "WAVE FLOW / GULL FLAP";
    case ShowPlan::Bugi:
        return "BUGI GREETING";
    case ShowPlan::Ship:
        return "SHIP CRUISE";
    case ShowPlan::Finale:
        return "FIREWORK RISE / BURST / FALL";
    default:
        return "FORMATION HOLD";
    }
}
} // namespace SceneMotion
