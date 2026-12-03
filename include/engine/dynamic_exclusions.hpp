#ifndef OSRM_ENGINE_DYNAMIC_EXCLUSIONS_HPP
#define OSRM_ENGINE_DYNAMIC_EXCLUSIONS_HPP

#include "extractor/class_data.hpp"
#include "engine/dynamic_exclusion_geometry.hpp"
#include "util/coordinate.hpp"
#include "util/typedefs.hpp"

#include <chrono>
#include <unordered_set>
#include <vector>

namespace osrm::engine::dynamic
{
using CellClasses = std::vector<std::vector<extractor::ClassData>>;
inline Point point(const util::Coordinate coordinate)
{ return {static_cast<std::int32_t>(coordinate.lon), static_cast<std::int32_t>(coordinate.lat)}; }

struct Restrictions
{
    extractor::ClassData mask = 0;
    const CellClasses *cell_classes = nullptr;
    std::vector<Ring> polygons;
    std::unordered_set<NodeID> blocked_nodes;
    std::vector<std::unordered_set<CellID>> affected_cells;
    std::chrono::steady_clock::time_point started = std::chrono::steady_clock::now();
    std::size_t expansions = 0;
    unsigned search_depth = 0;
    bool exhausted = false;
    bool enabled() const { return mask != 0 || !polygons.empty(); }
    bool excludes(NodeID node, extractor::ClassData classes) const
    { return (classes & mask) != 0 || blocked_nodes.count(node) != 0; }
    bool budget()
    {
        if ((++expansions & 1023) == 0 &&
            (expansions > 2000000 ||
             std::chrono::steady_clock::now() - started > std::chrono::seconds(5)))
            exhausted = true;
        return !exhausted;
    }
};
inline thread_local Restrictions *active = nullptr;

struct Scope
{
    Restrictions *previous;
    explicit Scope(Restrictions &restrictions) : previous(active)
    { active = restrictions.enabled() ? &restrictions : nullptr; }
    ~Scope() { active = previous; }
    Scope(const Scope &) = delete;
    Scope &operator=(const Scope &) = delete;
};
struct SearchScope
{
    Restrictions *context;
    SearchScope() : context(active)
    {
        if (context)
            ++context->search_depth;
    }
    ~SearchScope()
    {
        if (context)
            --context->search_depth;
    }
};
inline bool cancelled() { return active && active->search_depth == 1 && !active->budget(); }

template <typename Partition>
LevelID queryLevel(LevelID level, NodeID node, const Partition &partition)
{
    if (!active)
        return level;
    while (level > 0)
    {
        const auto cell = partition.GetCell(level, node);
        const bool polygon_affected =
            level < active->affected_cells.size() && active->affected_cells[level].count(cell) != 0;
        const bool class_affected =
            active->cell_classes && ((*active->cell_classes)[level][cell] & active->mask) != 0;
        if (!polygon_affected && !class_affected)
            break;
        --level;
    }
    return level;
}
} // namespace osrm::engine::dynamic
#endif
