#include "Collision.h"
#include "Config.h"
#include <stdexcept>

#include <vector>
#include <unordered_map>
#include <algorithm>
#include <cmath>
#include <chrono>
#include <cstdint>
#include <limits>
namespace collision_detail
{
struct V
{
    double x, y, z;
    V operator+(V b) const
    {
        return {x + b.x, y + b.y, z + b.z};
    }
    V operator-(V b) const
    {
        return {x - b.x, y - b.y, z - b.z};
    }
    V operator*(double s) const
    {
        return {x * s, y * s, z * s};
    }
};
inline double dot(V a, V b)
{
    return a.x * b.x + a.y * b.y + a.z * b.z;
}
struct Motion
{
    V a, b;
};
const int N = 2500;
const double SAFE = 2.0;
using Pair = std::uint64_t;
inline Pair encode(int i, int j)
{
    return (Pair(i) << 32) | unsigned(j);
}
inline double minimum2(const Motion &a, const Motion &b)
{
    V r = a.a - b.a, v = (a.b - a.a) - (b.b - b.a);
    double vv = dot(v, v), t = vv > 0 ? std::max(0.0, std::min(1.0, -dot(r, v) / vv)) : 0;
    V p = r + v * t;
    return dot(p, p);
}
using Clock = std::chrono::steady_clock;
inline double ms(Clock::time_point t)
{
    return std::chrono::duration<double, std::milli>(Clock::now() - t).count();
}
struct Result
{
    std::vector<Pair> hits;
    std::uint64_t candidates = 0, entries = 0;
    int maxCell = 0;
    double totalMs = 0, buildMs = 0, searchMs = 0, min2 = std::numeric_limits<double>::infinity();
};
inline Result brute(const std::vector<Motion> &m, double radius = SAFE)
{
    Result r;
    auto start = Clock::now();
    for (int i = 0; i < int(m.size()); ++i)
        for (int j = i + 1; j < int(m.size()); ++j)
        {
            ++r.candidates;
            double d = minimum2(m[i], m[j]);
            r.min2 = std::min(r.min2, d);
            if (d < radius * radius)
                r.hits.push_back(encode(i, j));
        }
    r.totalMs = ms(start);
    return r;
}
struct Key
{
    int x, y, z;
    bool operator==(const Key &b) const
    {
        return x == b.x && y == b.y && z == b.z;
    }
};
struct Hash
{
    size_t operator()(Key k) const
    {
        std::uint64_t h = std::uint32_t(k.x) * std::uint64_t(73856093);
        h ^= std::uint32_t(k.y) * std::uint64_t(19349663);
        h ^= std::uint32_t(k.z) * std::uint64_t(83492791);
        return size_t(h);
    }
};
struct Box
{
    Key lo, hi;
};
inline Box sweptBox(const Motion &m, double radius, double cell)
{
    double p = radius * .5;
    return {{int(std::floor((std::min(m.a.x, m.b.x) - p) / cell)),
             int(std::floor((std::min(m.a.y, m.b.y) - p) / cell)),
             int(std::floor((std::min(m.a.z, m.b.z) - p) / cell))},
            {int(std::floor((std::max(m.a.x, m.b.x) + p) / cell)),
             int(std::floor((std::max(m.a.y, m.b.y) + p) / cell)),
             int(std::floor((std::max(m.a.z, m.b.z) + p) / cell))}};
}
// Insert each radius/2-expanded swept AABB in every touched cell.
// A distance < radius implies overlapping expanded AABBs at that time,
// so the pair shares at least one cell. Never cap cell occupancy or candidates.
inline Result grid(const std::vector<Motion> &m, double radius = SAFE, double cell = SAFE)
{
    Result r;
    auto start = Clock::now();
    std::unordered_map<Key, std::vector<int>, Hash> cells;
    cells.reserve(m.size() * 10);
    std::vector<Box> boxes;
    boxes.reserve(m.size());
    for (int i = 0; i < int(m.size()); ++i)
    {
        Box b = sweptBox(m[i], radius, cell);
        boxes.push_back(b);
        for (int x = b.lo.x; x <= b.hi.x; ++x)
            for (int y = b.lo.y; y <= b.hi.y; ++y)
                for (int z = b.lo.z; z <= b.hi.z; ++z)
                {
                    auto &v = cells[{x, y, z}];
                    v.push_back(i);
                    ++r.entries;
                    r.maxCell = std::max(r.maxCell, int(v.size()));
                }
    }
    r.buildMs = ms(start);
    auto search = Clock::now();
    std::vector<int> stamp(m.size(), -1);
    for (int i = 0; i < int(m.size()); ++i)
    {
        Box b = boxes[i];
        for (int x = b.lo.x; x <= b.hi.x; ++x)
            for (int y = b.lo.y; y <= b.hi.y; ++y)
                for (int z = b.lo.z; z <= b.hi.z; ++z)
                {
                    const auto &v = cells.find({x, y, z})->second;
                    for (int j : v)
                    {
                        if (j <= i || stamp[j] == i)
                            continue;
                        stamp[j] = i;
                        ++r.candidates;
                        double d = minimum2(m[i], m[j]);
                        r.min2 = std::min(r.min2, d);
                        if (d < radius * radius)
                            r.hits.push_back(encode(i, j));
                    }
                }
    }
    r.searchMs = ms(search);
    r.totalMs = ms(start);
    return r;
}
inline bool same(Result &a, Result &b)
{
    std::sort(a.hits.begin(), a.hits.end());
    std::sort(b.hits.begin(), b.hits.end());
    return a.hits == b.hits;
}
} // namespace collision_detail

namespace
{
// Conservative continuous broad phase for the current lane-constrained choreography.
// Within each row: every adjacent x gap is >= clearance at both endpoints.
// Between rows: ALL y slabs OR ALL z slabs are ordered and separated at both endpoints.
// Every pair difference is linear inside this interval, so these inequalities hold
// throughout it. When any precondition fails, the ordinary swept-grid path is used.
bool TrySeparationCertificate(const DroneFleet &a, const DroneFleet &b)
{
    if (a.size() != b.size() || a.size() != Config::DroneCount || Config::Columns <= 0 ||
        a.size() % Config::Columns != 0 || Config::MinDistance <= 0)
        return false;
    const double clearance = Config::MinDistance;
    bool allY = true, allZ = true;
    double previousAYMax = 0, previousBYMax = 0, previousAZMax = 0, previousBZMax = 0;
    const int rows = int(a.size()) / Config::Columns;
    for (int row = 0; row < rows; ++row)
    {
        double ayMin = std::numeric_limits<double>::infinity(), ayMax = -ayMin;
        double byMin = ayMin, byMax = -ayMin, azMin = ayMin, azMax = -ayMin, bzMin = ayMin,
               bzMax = -ayMin;
        for (int col = 0; col < Config::Columns; ++col)
        {
            int i = row * Config::Columns + col;
            if (a[i].id != b[i].id)
                return false;
            const Vec3 &x = a[i].position;
            const Vec3 &y = b[i].position;
            if (!std::isfinite(x.x) || !std::isfinite(x.y) || !std::isfinite(x.z) ||
                !std::isfinite(y.x) || !std::isfinite(y.y) || !std::isfinite(y.z))
                throw std::invalid_argument("Non-finite drone coordinates");
            if (col > 0 &&
                (x.x - a[i - 1].position.x < clearance || y.x - b[i - 1].position.x < clearance))
                return false;
            ayMin = std::min(ayMin, x.y);
            ayMax = std::max(ayMax, x.y);
            byMin = std::min(byMin, y.y);
            byMax = std::max(byMax, y.y);
            azMin = std::min(azMin, x.z);
            azMax = std::max(azMax, x.z);
            bzMin = std::min(bzMin, y.z);
            bzMax = std::max(bzMax, y.z);
        }
        if (row > 0)
        {
            allY = allY && ayMin - previousAYMax >= clearance && byMin - previousBYMax >= clearance;
            allZ = allZ && azMin - previousAZMax >= clearance && bzMin - previousBZMax >= clearance;
        }
        previousAYMax = ayMax;
        previousBYMax = byMax;
        previousAZMax = azMax;
        previousBZMax = bzMax;
    }
    return allY || allZ;
}

// Disjoint swept x slabs eliminate pairs in different columns. Pairs inside each
// column still get the exact continuous 3D distance test (61,250 pairs for 50x50).
bool TryColumnSlabs(const DroneFleet &a, const DroneFleet &b)
{
    if (a.size() != b.size() || a.size() != Config::DroneCount || Config::Columns <= 0 ||
        a.size() % Config::Columns != 0)
        return false;
    double previousAMax = 0, previousBMax = 0;
    for (int col = 0; col < Config::Columns; ++col)
    {
        double amin = 1e300, amax = -1e300, bmin = 1e300, bmax = -1e300;
        for (int row = 0; row < int(a.size()) / Config::Columns; ++row)
        {
            int i = row * Config::Columns + col;
            if (a[i].id != b[i].id)
                return false;
            amin = std::min(amin, a[i].position.x);
            amax = std::max(amax, a[i].position.x);
            bmin = std::min(bmin, b[i].position.x);
            bmax = std::max(bmax, b[i].position.x);
        }
        if (col > 0 && (amin - previousAMax < Config::MinDistance ||
                        bmin - previousBMax < Config::MinDistance))
            return false;
        previousAMax = amax;
        previousBMax = bmax;
    }
    return true;
}

// The routing planner keeps ordered, disjoint z bands for different ID rows.
// Endpoint slab separation on the same axis proves separation throughout a linear step.
bool TryRowSlabs(const DroneFleet &a, const DroneFleet &b)
{
    if (a.size() != b.size() || a.size() != Config::DroneCount || Config::Columns <= 0 ||
        a.size() % Config::Columns != 0)
        return false;
    double previousAMax = 0, previousBMax = 0;
    for (int row = 0; row < int(a.size()) / Config::Columns; ++row)
    {
        double amin = 1e300, amax = -1e300, bmin = 1e300, bmax = -1e300;
        for (int col = 0; col < Config::Columns; ++col)
        {
            int i = row * Config::Columns + col;
            if (a[i].id != b[i].id)
                return false;
            amin = std::min(amin, a[i].position.z);
            amax = std::max(amax, a[i].position.z);
            bmin = std::min(bmin, b[i].position.z);
            bmax = std::max(bmax, b[i].position.z);
        }
        if (row > 0 && (amin - previousAMax < Config::MinDistance ||
                        bmin - previousBMax < Config::MinDistance))
            return false;
        previousAMax = amax;
        previousBMax = bmax;
    }
    return true;
}

// With disjoint row z bands already certified, sort each row by source x.
// The SAME ID order must retain >=clearance x gaps at the other endpoint.
// This proves all within-row pairs separated throughout the linear time step,
// even though persistent IDs have been permuted by target assignment.
bool TryOrderedRows(const DroneFleet &a, const DroneFleet &b)
{
    for (int row = 0; row < int(a.size()) / Config::Columns; ++row)
    {
        std::vector<int> order;
        for (int col = 0; col < Config::Columns; ++col)
        {
            int i = row * Config::Columns + col;
            const auto &p = a[i].position;
            const auto &q = b[i].position;
            if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
                !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z))
                throw std::invalid_argument("Non-finite drone coordinates");
            order.push_back(i);
        }
        std::sort(order.begin(), order.end(),
                  [&](int i, int j) { return a[i].position.x < a[j].position.x; });
        for (int j = 1; j < int(order.size()); ++j)
            if (a[order[j]].position.x - a[order[j - 1]].position.x < Config::MinDistance ||
                b[order[j]].position.x - b[order[j - 1]].position.x < Config::MinDistance)
                return false;
    }
    return true;
}

std::vector<collision_detail::Motion> input(const DroneFleet &a, const DroneFleet &b)
{
    if (a.size() != b.size())
        throw std::invalid_argument("Fleet sizes differ");
    std::vector<collision_detail::Motion> m;
    m.reserve(a.size());
    for (int i = 0; i < int(a.size()); ++i)
    {
        if (a[i].id != b[i].id)
            throw std::invalid_argument("Drone ID order differs");
        const auto &p = a[i].position;
        const auto &q = b[i].position;
        if (!std::isfinite(p.x) || !std::isfinite(p.y) || !std::isfinite(p.z) ||
            !std::isfinite(q.x) || !std::isfinite(q.y) || !std::isfinite(q.z))
            throw std::invalid_argument("Non-finite drone coordinates");
        m.push_back({{p.x, p.y, p.z}, {q.x, q.y, q.z}});
    }
    return m;
}
Collision::Result convert(const collision_detail::Result &r, const DroneFleet &fleet,
                          const std::vector<collision_detail::Motion> &m)
{
    Collision::Result out;
    out.checkedPairCount = int(r.candidates);
    out.maxCellOccupancy = r.maxCell;
    out.elapsedMs = r.totalMs;
    out.hasCollision = !r.hits.empty();
    for (auto pair : r.hits)
    {
        int i = int(pair >> 32), j = unsigned(pair);
        Collision::CollisionPair p;
        p.firstId = fleet[i].id;
        p.secondId = fleet[j].id;
        p.minimumDistance = std::sqrt(collision_detail::minimum2(m[i], m[j]));
        out.pairs.push_back(p);
    }
    return out;
}
} // namespace
namespace Collision
{
Result Check(const DroneFleet &a, const DroneFleet &b)
{
    const auto start = collision_detail::Clock::now();
    if (TrySeparationCertificate(a, b))
    {
        Result result;
        result.separationCertified = true;
        result.elapsedMs = collision_detail::ms(start);
        return result;
    }
    if (TryRowSlabs(a, b))
    {
        if (TryOrderedRows(a, b))
        {
            Result result;
            result.separationCertified = true;
            result.elapsedMs = collision_detail::ms(start);
            return result;
        }
        auto m = input(a, b);
        Result result;
        result.rowPruned = true;
        for (int row = 0; row < int(a.size()) / Config::Columns; ++row)
            for (int i = 0; i < Config::Columns; ++i)
                for (int j = i + 1; j < Config::Columns; ++j)
                {
                    int first = row * Config::Columns + i, second = row * Config::Columns + j;
                    ++result.checkedPairCount;
                    double d2 = collision_detail::minimum2(m[first], m[second]);
                    if (d2 < Config::MinDistance * Config::MinDistance)
                    {
                        CollisionPair pair;
                        pair.firstId = a[first].id;
                        pair.secondId = a[second].id;
                        pair.minimumDistance = std::sqrt(d2);
                        result.pairs.push_back(pair);
                        result.hasCollision = true;
                    }
                }
        result.elapsedMs = collision_detail::ms(start);
        return result;
    }
    if (TryColumnSlabs(a, b))
    {
        auto m = input(a, b);
        Result result;
        result.columnPruned = true;
        const int rows = int(a.size()) / Config::Columns;
        for (int col = 0; col < Config::Columns; ++col)
            for (int r = 0; r < rows; ++r)
                for (int q = r + 1; q < rows; ++q)
                {
                    int i = r * Config::Columns + col, j = q * Config::Columns + col;
                    ++result.checkedPairCount;
                    double d2 = collision_detail::minimum2(m[i], m[j]);
                    if (d2 < Config::MinDistance * Config::MinDistance)
                    {
                        CollisionPair pair;
                        pair.firstId = a[i].id;
                        pair.secondId = a[j].id;
                        pair.minimumDistance = std::sqrt(d2);
                        result.pairs.push_back(pair);
                        result.hasCollision = true;
                    }
                }
        result.elapsedMs = collision_detail::ms(start);
        return result;
    }
    auto result = CheckGrid(a, b);
    result.elapsedMs = collision_detail::ms(start);
    return result;
}
Result CheckGrid(const DroneFleet &a, const DroneFleet &b)
{
    auto start = collision_detail::Clock::now();
    auto m = input(a, b);
    auto result = convert(collision_detail::grid(m, Config::MinDistance, Config::CellSize), a, m);
    result.elapsedMs = collision_detail::ms(start);
    return result;
}
Result CheckAllPairs(const DroneFleet &a, const DroneFleet &b)
{
    auto start = collision_detail::Clock::now();
    auto m = input(a, b);
    auto result = convert(collision_detail::brute(m, Config::MinDistance), a, m);
    result.elapsedMs = collision_detail::ms(start);
    return result;
}
} // namespace Collision
