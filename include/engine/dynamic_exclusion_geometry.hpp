#ifndef OSRM_ENGINE_DYNAMIC_EXCLUSION_GEOMETRY_HPP
#define OSRM_ENGINE_DYNAMIC_EXCLUSION_GEOMETRY_HPP

#include <algorithm>
#include <cstdint>
#include <vector>

namespace osrm::engine::dynamic
{
struct Point
{
    std::int64_t x, y;
    bool operator==(const Point &other) const { return x == other.x && y == other.y; }
};
using Ring = std::vector<Point>;

inline std::int64_t orientation(Point a, Point b, Point c)
{ return (b.x - a.x) * (c.y - a.y) - (b.y - a.y) * (c.x - a.x); }

inline bool onSegment(Point a, Point b, Point p)
{
    return orientation(a, b, p) == 0 && p.x >= std::min(a.x, b.x) && p.x <= std::max(a.x, b.x) &&
           p.y >= std::min(a.y, b.y) && p.y <= std::max(a.y, b.y);
}

inline bool intersects(Point a, Point b, Point c, Point d)
{
    const auto ab_c = orientation(a, b, c), ab_d = orientation(a, b, d);
    const auto cd_a = orientation(c, d, a), cd_b = orientation(c, d, b);
    if (ab_c == 0 && onSegment(a, b, c))
        return true;
    if (ab_d == 0 && onSegment(a, b, d))
        return true;
    if (cd_a == 0 && onSegment(c, d, a))
        return true;
    if (cd_b == 0 && onSegment(c, d, b))
        return true;
    return ((ab_c > 0) != (ab_d > 0)) && ((cd_a > 0) != (cd_b > 0));
}

inline bool contains(const Ring &ring, Point point)
{
    bool inside = false;
    for (std::size_t i = 0; i < ring.size(); ++i)
    {
        const auto a = ring[i], b = ring[(i + 1) % ring.size()];
        if (onSegment(a, b, point))
            return true;
        if ((a.y > point.y) != (b.y > point.y))
        {
            if ((orientation(a, b, point) > 0) == (b.y > a.y))
                inside = !inside;
        }
    }
    return inside;
}

inline bool intersects(const Ring &ring, Point a, Point b)
{
    if (contains(ring, a) || contains(ring, b))
        return true;
    for (std::size_t i = 0; i < ring.size(); ++i)
        if (intersects(a, b, ring[i], ring[(i + 1) % ring.size()]))
            return true;
    return false;
}

inline bool validRing(const Ring &ring)
{
    if (ring.size() < 3 || ring.size() > 512)
        return false;
    long double area = 0;
    for (std::size_t i = 0; i < ring.size(); ++i)
    {
        const auto a = ring[i], b = ring[(i + 1) % ring.size()];
        if (a == b)
            return false;
        area += static_cast<long double>(a.x) * b.y - static_cast<long double>(b.x) * a.y;
        const auto c = ring[(i + 2) % ring.size()];
        if (orientation(a, b, c) == 0 && (a.x - b.x) * (c.x - b.x) + (a.y - b.y) * (c.y - b.y) > 0)
            return false;
        for (std::size_t j = i + 1; j < ring.size(); ++j)
        {
            if (j == i + 1 || (i == 0 && j + 1 == ring.size()))
                continue;
            if (intersects(a, b, ring[j], ring[(j + 1) % ring.size()]))
                return false;
        }
    }
    return area != 0;
}
} // namespace osrm::engine::dynamic
#endif
