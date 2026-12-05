#include "Formation.h"
#include "Config.h"
#include "FormationData.h"
#include <algorithm>
#include <cmath>
#include <initializer_list>
#include <stdexcept>
#include <utility>

namespace
{
const double PI = 3.141592653589793;
Light color(float r, float g, float b, float brightness = .68f)
{
    Light c;
    c.r = r;
    c.g = g;
    c.b = b;
    c.brightness = brightness;
    return c;
}
struct Stroke
{
    std::vector<Vec3> points;
    Light ink;
};
// Source drawing coordinates use x rightwards and y downwards, like the reference images.
struct Component
{
    DroneGroup group;
    int stage, count;
    Light ink;
    MotionPart part = MotionPart::NONE;
    Vec3 pivot;
    double radius = 0;
    std::vector<Stroke> strokes;
    std::vector<Vec3> dots;
    Component(DroneGroup g, int s, int n, Light c) : group(g), stage(s), count(n), ink(c)
    {
    }
    void line(double x0, double y0, double x1, double y1)
    {
        strokes.push_back({{{x0, y0, 0}, {x1, y1, 0}}, ink});
    }
    void path(std::initializer_list<Vec3> points)
    {
        strokes.push_back({points, ink});
    }
    void curve(double x0, double y0, double x1, double y1, double x2, double y2, double x3,
               double y3)
    {
        Stroke stroke;
        stroke.ink = ink;
        for (int i = 0; i <= 40; ++i)
        {
            double t = i / 40.0, u = 1 - t;
            stroke.points.push_back(
                {u * u * u * x0 + 3 * u * u * t * x1 + 3 * u * t * t * x2 + t * t * t * x3,
                 u * u * u * y0 + 3 * u * u * t * y1 + 3 * u * t * t * y2 + t * t * t * y3, 0});
        }
        strokes.push_back(stroke);
    }
    void rect(double x0, double y0, double x1, double y1)
    {
        path({{x0, y0, 0}, {x1, y0, 0}, {x1, y1, 0}, {x0, y1, 0}, {x0, y0, 0}});
    }
    void ellipse(double x, double y, double rx, double ry)
    {
        const double k = .5522847498;
        curve(x + rx, y, x + rx, y + k * ry, x + k * rx, y + ry, x, y + ry);
        curve(x, y + ry, x - k * rx, y + ry, x - rx, y + k * ry, x - rx, y);
        curve(x - rx, y, x - rx, y - k * ry, x - k * rx, y - ry, x, y - ry);
        curve(x, y - ry, x + k * rx, y - ry, x + rx, y - k * ry, x + rx, y);
    }
};
struct Drawing
{
    double width, height, scale, baseY;
    std::vector<Component> components;
};
Drawing bugi()
{
    Drawing d{277, 340, .46, 8, {}};
    Light white = color(.80f, .88f, 1, .58f), red = color(1, .06f, .13f, .64f),
          yellow = color(1, .73f, .06f, .64f);
    Component body(DroneGroup::BUGI_OUTLINE, 1, 380, white);
    body.curve(78, 103, 76, 67, 94, 44, 117, 43);
    body.curve(117, 43, 138, 42, 166, 42, 184, 60);
    body.curve(184, 60, 199, 76, 200, 99, 201, 132);
    body.curve(201, 132, 202, 178, 213, 211, 210, 240);
    body.curve(210, 240, 208, 270, 190, 283, 160, 285);
    body.curve(160, 285, 133, 288, 109, 284, 90, 274);
    body.curve(90, 274, 65, 260, 61, 240, 64, 207);
    body.curve(64, 207, 68, 173, 74, 139, 78, 103);
    d.components.push_back(body);
    Component wings(DroneGroup::BUGI_DETAIL, 3, 140, white);
    wings.curve(66, 193, 51, 208, 24, 233, 8, 244);
    wings.curve(8, 244, 0, 253, 11, 257, 20, 251);
    wings.curve(20, 251, 39, 238, 53, 225, 64, 212);
    wings.curve(210, 193, 228, 208, 252, 230, 269, 244);
    wings.curve(269, 244, 280, 252, 270, 258, 259, 252);
    wings.curve(259, 252, 238, 240, 224, 225, 212, 214);
    wings.line(23, 239, 44, 220);
    wings.line(232, 221, 255, 241);
    d.components.push_back(wings);
    Component glasses(DroneGroup::BUGI_DETAIL, 3, 110, red);
    glasses.ellipse(117, 35, 14, 14);
    glasses.ellipse(159, 35, 14, 14);
    glasses.curve(131, 34, 136, 29, 140, 29, 145, 34);
    glasses.curve(103, 35, 94, 31, 90, 35, 89, 43);
    glasses.curve(173, 35, 183, 30, 187, 36, 187, 44);
    d.components.push_back(glasses);
    Component eyes(DroneGroup::BUGI_FACE, 2, 20, white);
    eyes.ellipse(117, 97, 4, 4);
    eyes.ellipse(159, 97, 4, 4);
    d.components.push_back(eyes);
    Component beak(DroneGroup::BUGI_FACE, 2, 40, yellow);
    beak.ellipse(138, 119, 25, 9);
    beak.line(116, 121, 160, 121);
    d.components.push_back(beak);
    Component legs(DroneGroup::BUGI_DETAIL, 3, 30, yellow);
    legs.line(111, 286, 111, 306);
    legs.line(118, 286, 118, 306);
    legs.line(158, 286, 158, 306);
    legs.line(165, 286, 165, 306);
    d.components.push_back(legs);
    Component shoes(DroneGroup::BUGI_DETAIL, 3, 120, white);
    shoes.path({{78, 330, 0},
                {82, 319, 0},
                {101, 307, 0},
                {116, 307, 0},
                {128, 324, 0},
                {128, 333, 0},
                {77, 333, 0}});
    shoes.path({{148, 333, 0},
                {148, 323, 0},
                {160, 307, 0},
                {175, 307, 0},
                {194, 319, 0},
                {199, 330, 0},
                {199, 333, 0},
                {148, 333, 0}});
    shoes.line(84, 328, 124, 328);
    shoes.line(151, 328, 193, 328);
    for (int k = 0; k < 3; ++k)
    {
        shoes.line(94 + k * 7, 316 - k * 2, 100 + k * 7, 320 - k * 2);
        shoes.line(160 + k * 7, 314 + k * 2, 165 + k * 7, 318 + k * 2);
    }
    d.components.push_back(shoes);
    Component flowers(DroneGroup::BUGI_DETAIL, 3, 60, red);
    for (double x : {116.0, 158.0})
        for (int p = 0; p < 5; ++p)
        {
            double a = 2 * PI * p / 5;
            flowers.ellipse(x + 2.8 * std::cos(a), 317 + 2.8 * std::sin(a), 2.3, 2.3);
        }
    d.components.push_back(flowers);
    return d;
}
Drawing ship()
{
    Drawing d{592, 197, .50, 45, {}};
    Light blue = color(.06f, .25f, 1, .65f), white = color(.79f, .87f, 1, .62f);
    Component hull(DroneGroup::HULL, 1, 550, blue);
    hull.path({{12, 135, 0},
               {478, 135, 0},
               {500, 116, 0},
               {581, 112, 0},
               {546, 145, 0},
               {539, 172, 0},
               {37, 172, 0},
               {12, 135, 0}});
    hull.line(17, 140, 478, 140);
    hull.line(37, 172, 539, 172);
    for (int k = 0; k < 28; ++k)
        hull.line(44 + k * 16, 146, 45 + k * 16, 146);
    hull.rect(534, 129, 538, 133);
    hull.rect(541, 129, 545, 133);
    d.components.push_back(hull);
    Component cabin(DroneGroup::CABIN, 1, 430, white);
    cabin.path({{20, 135, 0},
                {20, 117, 0},
                {35, 117, 0},
                {35, 87, 0},
                {74, 87, 0},
                {74, 72, 0},
                {139, 72, 0},
                {139, 135, 0}});
    cabin.rect(72, 65, 145, 76);
    cabin.line(78, 68, 139, 68);
    cabin.line(77, 78, 137, 78);
    for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c)
            cabin.rect(96 + c * 10, 85 + r * 17, 100 + c * 10, 90 + r * 17);
    for (int r = 0; r < 3; ++r)
        cabin.line(41, 98 + r * 10, 68, 98 + r * 10);
    cabin.line(104, 16, 104, 65);
    cabin.line(91, 31, 120, 31);
    cabin.line(90, 47, 90, 65);
    cabin.line(122, 43, 122, 65);
    cabin.line(136, 50, 136, 65);
    cabin.ink = color(1, .24f, .42f, .63f);
    cabin.path({{45, 85, 0}, {54, 47, 0}, {69, 47, 0}, {74, 85, 0}});
    cabin.line(52, 56, 70, 56);
    cabin.line(50, 63, 71, 63);
    d.components.push_back(cabin);
    const float colors[6][3] = {{1, .62f, .12f}, {.79f, .15f, .75f}, {.06f, .8f, .56f},
                                {.10f, .47f, 1}, {.81f, .26f, 1},    {.97f, .27f, .34f}};
    for (int tier = 0; tier < 3; ++tier)
    {
        Component boxes(tier == 0   ? DroneGroup::BOX_1
                        : tier == 1 ? DroneGroup::BOX_2
                                    : DroneGroup::BOX_3,
                        tier + 2,
                        tier == 0   ? 480
                        : tier == 1 ? 430
                                    : 250,
                        color(1, 1, 1));
        int n = tier == 2 ? 3 : 7;
        for (int c = 0; c < n; ++c)
        {
            double x = 145 + c * 49 + (tier == 2 ? 147 : 0), y = 112 - tier * 23;
            auto p = colors[(c + tier * 2) % 6];
            boxes.ink = color(p[0], p[1], p[2], .60f);
            boxes.rect(x, y, x + 44, y + 20);
            boxes.line(x + 2, y + 2, x + 42, y + 2);
            for (int rib = 1; rib < 6; ++rib)
                boxes.line(x + rib * 7.2, y + 4, x + rib * 7.2, y + 18);
        }
        d.components.push_back(boxes);
    }
    return d;
}
void appendSamples(const Component &c, const Drawing &drawing, DroneFleet &out)
{
    auto add = [&](Vec3 p, Light ink)
    {
        DroneState d;
        d.position = {(p.x - drawing.width * .5) * drawing.scale,
                      drawing.baseY + (drawing.height - p.y) * drawing.scale, 0};
        d.group = c.group;
        d.stage = c.stage;
        d.light = ink;
        d.motion.part = c.part;
        d.motion.phase = std::fmod((out.size() + .5) * .6180339887498948, 1.0);
        auto world = [&](double x, double y)
        {
            return Vec3{(x - drawing.width * .5) * drawing.scale,
                        drawing.baseY + (drawing.height - y) * drawing.scale, 0};
        };
        d.motion.pivot = world(c.pivot.x, c.pivot.y);
        d.motion.radius = c.radius * drawing.scale;
        if (c.group == DroneGroup::BUGI_DETAIL && p.y > 190 && p.y < 258)
        {
            if (p.x < 70)
            {
                d.motion.part = MotionPart::BUGI_LEFT_ARM;
                d.motion.pivot = world(66, 193);
            }
            if (p.x > 208)
            {
                d.motion.part = MotionPart::BUGI_RIGHT_ARM;
                d.motion.pivot = world(210, 193);
            }
        }
        out.push_back(d);
    };
    if (!c.dots.empty())
    {
        if (int(c.dots.size()) < c.count)
            throw std::logic_error("Too few fill points");
        for (int i = 0; i < c.count; ++i)
            add(c.dots[std::min(int(c.dots.size()) - 1, int((i + .5) * c.dots.size() / c.count))],
                c.ink);
        return;
    }
    struct Segment
    {
        Vec3 a, b;
        Light ink;
        double end;
    };
    std::vector<Segment> segments;
    double length = 0;
    for (const auto &stroke : c.strokes)
        for (int i = 1; i < int(stroke.points.size()); ++i)
        {
            auto a = stroke.points[i - 1], b = stroke.points[i];
            double dx = b.x - a.x, dy = b.y - a.y;
            double n = std::sqrt(dx * dx + dy * dy);
            if (n > 1e-10)
            {
                length += n;
                segments.push_back({a, b, stroke.ink, length});
            }
        }
    if (segments.empty())
        throw std::logic_error("Empty visible formation component");
    int segment = 0;
    for (int i = 0; i < c.count; ++i)
    {
        double target = (i + .5) * length / c.count;
        while (segment + 1 < int(segments.size()) && target > segments[segment].end)
            ++segment;
        const auto &s = segments[segment];
        double start = segment ? segments[segment - 1].end : 0;
        double t = (target - start) / (s.end - start);
        add({s.a.x + (s.b.x - s.a.x) * t, s.a.y + (s.b.y - s.a.y) * t, 0}, s.ink);
    }
}
// Approved mockup scenes come from FormationData (world metres, colour already chosen).
void appendTable(const FormationData::Table &table, DroneFleet &out)
{
    for (int i = 0; i < table.count; ++i)
    {
        const auto &p = table.points[i];
        DroneState d;
        d.position = {p.x, p.y, 0};
        d.group = p.group;
        d.stage = p.stage;
        d.light = color(p.r / 255.f, p.g / 255.f, p.b / 255.f, p.brightness / 255.f);
        d.motion.part = p.part;
        d.motion.phase = std::fmod((out.size() + .5) * .6180339887498948, 1.0);
        for (int k = 0; k < table.pivotCount; ++k)
            if (table.pivots[k].part == p.part)
            {
                d.motion.pivot = {table.pivots[k].x, table.pivots[k].y, 0};
                d.motion.radius = table.pivots[k].radius;
            }
        out.push_back(d);
    }
}
// Sort arc samples across 50 depth lanes. Isotonic fitting makes the smallest
// squared x adjustment needed to keep every row's adjacent gap at least 2.5m.
// Unlike vertical-column intersection sampling, the drawing retains curved trails
// and interior feather/LED lattices. No drone is removed from the safety check.
DroneFleet pack(DroneFleet points)
{
    if (points.size() > Config::DroneCount)
        throw std::logic_error("Formation exceeds drone budget");
    const int missing = Config::DroneCount - int(points.size());
    for (int i = 0; i < missing; ++i)
    {
        DroneState d;
        d.position = {-158 + (i + .5) * 316 / missing, 18, 0};
        d.light.brightness = 0;
        points.push_back(d);
    }
    std::stable_sort(points.begin(), points.end(),
                     [](const DroneState &a, const DroneState &b)
                     {
                         if (a.position.x != b.position.x)
                             return a.position.x < b.position.x;
                         return a.position.y < b.position.y;
                     });
    DroneFleet fleet(Config::DroneCount);
    const int rows = Config::DroneCount / Config::Columns;
    const double gap = Config::TrackSpacing + 1e-6;
    struct Block
    {
        double sum;
        int first, last, count;
    };
    for (int row = 0; row < rows; ++row)
    {
        std::vector<Block> blocks;
        for (int col = 0; col < Config::Columns; ++col)
        {
            int id = row * Config::Columns + col;
            fleet[id] = points[col * rows + row];
            fleet[id].id = id;
            fleet[id].position.z = (row - (rows - 1) * .5) * Config::TrackSpacing;
            blocks.push_back({fleet[id].position.x - col * gap, col, col, 1});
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
            for (int col = block.first; col <= block.last; ++col)
            {
                int id = row * Config::Columns + col;
                fleet[id].position.x = block.sum / block.count + col * gap;
                if (fleet[id].light.brightness <= 0)
                    fleet[id].position.y = 18 + row * .3;
            }
    }
    // One launch-trail point per burst in each depth row. All other burst points
    // remain present and collision-checked while their light is off during ascent.
    for (int row = 0; row < rows; ++row)
        for (auto part : {MotionPart::FIREWORK_1, MotionPart::FIREWORK_2, MotionPart::FIREWORK_3})
        {
            int best = -1;
            double score = 1e300;
            for (int col = 0; col < Config::Columns; ++col)
            {
                int i = row * Config::Columns + col;
                const auto &d = fleet[i];
                if (d.motion.part != part)
                    continue;
                double value = std::abs(d.position.x - d.motion.pivot.x) +
                               .05 * std::abs(d.position.y - d.motion.pivot.y);
                if (value < score)
                {
                    score = value;
                    best = i;
                }
            }
            if (best >= 0)
                fleet[best].motion.trail = true;
        }
    return fleet;
}
} // namespace
namespace Formation
{
static_assert(Config::DroneCount == Config::Columns * 50, "This prototype uses 50 depth lanes");
DroneFleet Create(ShowPlan::Scene scene)
{
    DroneFleet points;
    points.reserve(Config::DroneCount);
    auto table = FormationData::Get(scene);
    if (table.count > 0)
        appendTable(table, points);
    else
    {
        Drawing d = scene == ShowPlan::Bugi ? bugi() : ship();
        for (const auto &c : d.components)
            appendSamples(c, d, points);
    }
    return pack(std::move(points));
}
DroneFleet CreateInitialFormation()
{
    DroneFleet grid;
    grid.reserve(Config::DroneCount);
    for (int row = 0; row < 50; ++row)
        for (int col = 0; col < Config::Columns; ++col)
        {
            DroneState d;
            d.id = row * Config::Columns + col;
            d.position = {(col - 24.5) * Config::TrackSpacing, 30 + row * Config::TrackSpacing, 0};
            d.light = color(.25f, .72f, 1, .72f);
            grid.push_back(d);
        }
    return grid;
}
} // namespace Formation
