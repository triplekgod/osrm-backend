#include "engine/plugins/viaroute.hpp"
#include "engine/api/route_api.hpp"
#include "engine/area_route.hpp"
#include "engine/routing_algorithms.hpp"
#include "engine/status.hpp"

#include "util/for_each_pair.hpp"
#include "util/integer_range.hpp"

#include <cstdlib>

#include <algorithm>
#include <string>
#include <vector>

namespace osrm::engine::plugins
{

ViaRoutePlugin::ViaRoutePlugin(int max_locations_viaroute,
                               int max_alternatives,
                               std::optional<double> default_radius)
    : BasePlugin(default_radius), max_locations_viaroute(max_locations_viaroute),
      max_alternatives(max_alternatives)
{
}

Status ViaRoutePlugin::HandleRequest(
    const RoutingAlgorithmsInterface &algorithms,
    const api::RouteParameters &route_parameters,
    osrm::engine::api::ResultT &result,
    const DataFacade<routing_algorithms::mld::Algorithm> *mld_facade) const
{
    BOOST_ASSERT(route_parameters.IsValid());

    if (!algorithms.HasShortestPathSearch() && route_parameters.coordinates.size() > 2)
    {
        return Error("NotImplemented",
                     "Shortest path search is not implemented for the chosen search algorithm. "
                     "Only two coordinates supported.",
                     result);
    }

    if (!algorithms.HasDirectShortestPathSearch() && !algorithms.HasShortestPathSearch())
    {
        return Error(
            "NotImplemented",
            "Direct shortest path search is not implemented for the chosen search algorithm.",
            result);
    }

    if (max_locations_viaroute > 0 &&
        (static_cast<int>(route_parameters.coordinates.size()) > max_locations_viaroute))
    {
        return Error("TooBig",
                     "Number of entries " + std::to_string(route_parameters.coordinates.size()) +
                         " is higher than current maximum (" +
                         std::to_string(max_locations_viaroute) + ")",
                     result);
    }

    // Takes care of alternatives=n and alternatives=true
    if ((route_parameters.number_of_alternatives > static_cast<unsigned>(max_alternatives)) ||
        (route_parameters.alternatives && max_alternatives == 0))
    {
        return Error("TooBig",
                     "Requested number of alternatives is higher than current maximum (" +
                         std::to_string(max_alternatives) + ")",
                     result);
    }

    if (!CheckAllCoordinates(route_parameters.coordinates))
    {
        return Error("InvalidValue", "Invalid coordinate value.", result);
    }

    // Error: first and last points should be waypoints
    if (!route_parameters.waypoints.empty() &&
        (route_parameters.waypoints[0] != 0 ||
         route_parameters.waypoints.back() != (route_parameters.coordinates.size() - 1)))
    {
        return Error(
            "InvalidValue", "First and last coordinates must be specified as waypoints.", result);
    }

    if (!CheckAlgorithms(route_parameters, algorithms, result))
        return Status::Error;

    const auto &facade = algorithms.GetFacade();
    dynamic::Restrictions restrictions;
    if (!route_parameters.exclude_polygons.empty() && !mld_facade)
        return Error("NotImplemented", "Dynamic polygons require MLD.", result);
    if (mld_facade)
    {
        for (const auto &name : route_parameters.exclude)
        {
            if (name == "none")
                continue;
            bool found = false;
            for (unsigned index = 0; index <= extractor::MAX_CLASS_INDEX; ++index)
            {
                const auto bit = static_cast<extractor::ClassData>(1u << index);
                const auto names = facade.GetClasses(bit);
                if (!names.empty() && !name.empty() && names.front() == name)
                {
                    restrictions.mask |= bit;
                    found = true;
                }
            }
            if (!found)
                return Error("InvalidValue", "Unknown exclusion class: " + name, result);
        }
        if (restrictions.mask)
            restrictions.cell_classes = &mld_facade->GetDynamicCellClasses();
        const auto &partition = mld_facade->GetMultiLevelPartition();
        restrictions.affected_cells.resize(partition.GetNumberOfLevels());
        std::size_t scanned = 0;
        for (const auto &input : route_parameters.exclude_polygons)
        {
            dynamic::Ring ring;
            for (const auto &[lon, lat] : input)
                ring.push_back({std::llround(lon * COORDINATE_PRECISION),
                                std::llround(lat * COORDINATE_PRECISION)});
            if (ring.size() > 1 && ring.front() == ring.back())
                ring.pop_back();
            if (!dynamic::validRing(ring))
                return Error(
                    "InvalidValue", "Exclusion ring must be simple and nondegenerate.", result);
            auto low = ring.front(), high = low;
            for (const auto point : ring)
            {
                low.x = std::min(low.x, point.x);
                low.y = std::min(low.y, point.y);
                high.x = std::max(high.x, point.x);
                high.y = std::max(high.y, point.y);
            }
            if (high.x - low.x > 180000000)
                return Error("InvalidValue", "Antimeridian polygons are not supported.", result);
            for (const auto coordinate : route_parameters.coordinates)
                if (dynamic::contains(ring, dynamic::point(coordinate)))
                    return Error(
                        "NoRoute", "A waypoint is inside or on an excluded polygon.", result);
            constexpr std::int64_t tile_size = 250000;
            const auto columns = (high.x - low.x) / tile_size + 1;
            const auto rows = (high.y - low.y) / tile_size + 1;
            if (columns * rows > 4096)
                return Error("TooBig", "Exclusion polygon bounding box is too large.", result);
            for (auto x = low.x; x <= high.x; x += tile_size)
                for (auto y = low.y; y <= high.y; y += tile_size)
                {
                    const util::Coordinate south_west{util::FixedLongitude{static_cast<int>(x)},
                                                      util::FixedLatitude{static_cast<int>(y)}};
                    const util::Coordinate north_east{
                        util::FixedLongitude{static_cast<int>(std::min(high.x, x + tile_size))},
                        util::FixedLatitude{static_cast<int>(std::min(high.y, y + tile_size))}};
                    const auto edges = facade.GetEdgesInBox(south_west, north_east);
                    for (const auto &edge : edges)
                    {
                        if (++scanned > 1000000 || !restrictions.budget())
                            return Error("TooBig", "Polygon candidate budget exceeded.", result);
                        const auto a = dynamic::point(facade.GetCoordinateOfNode(edge.u));
                        const auto b = dynamic::point(facade.GetCoordinateOfNode(edge.v));
                        if (!dynamic::intersects(ring, a, b))
                            continue;
                        for (const auto segment :
                             {edge.forward_segment_id, edge.reverse_segment_id})
                        {
                            if (!segment.enabled)
                                continue;
                            restrictions.blocked_nodes.insert(segment.id);
                            for (LevelID level = 1; level < partition.GetNumberOfLevels(); ++level)
                                restrictions.affected_cells[level].insert(
                                    partition.GetCell(level, segment.id));
                        }
                    }
                }
            restrictions.polygons.push_back(std::move(ring));
        }
    }
    if (restrictions.enabled() &&
        (route_parameters.alternatives || route_parameters.number_of_alternatives > 0))
        return Error(
            "NotImplemented", "Alternatives with dynamic exclusions are not supported.", result);
    dynamic::Scope restriction_scope(restrictions);
    auto snapping_parameters = route_parameters;
    if (restrictions.enabled())
    {
        snapping_parameters.hints.clear();
        if (snapping_parameters.radiuses.empty())
            snapping_parameters.radiuses.resize(snapping_parameters.coordinates.size(), 200.);
    }
    auto phantom_node_pairs = GetPhantomNodes(facade, snapping_parameters);
    if (phantom_node_pairs.size() != route_parameters.coordinates.size())
    {
        return Error("NoSegment",
                     MissingPhantomErrorMessage(phantom_node_pairs, route_parameters.coordinates),
                     result);
    }
    BOOST_ASSERT(phantom_node_pairs.size() == route_parameters.coordinates.size());

    auto snapped_phantoms = SnapPhantomNodes(std::move(phantom_node_pairs));

    api::RouteAPI route_api{facade, route_parameters};

    // TODO: in v6 we should remove the boolean and only keep the number parameter.
    // For now just force them to be in sync. and keep backwards compatibility.
    const auto wants_alternatives =
        (max_alternatives > 0) &&
        (route_parameters.alternatives || route_parameters.number_of_alternatives > 0);
    const auto number_of_alternatives = std::max(1u, route_parameters.number_of_alternatives);

    InternalManyRoutesResult routes;
    // Alternatives do not support vias, only direct s,t queries supported
    // See the implementation notes and high-level outline.
    // https://github.com/Project-OSRM/osrm-backend/issues/3905
    if (2 == snapped_phantoms.size() && algorithms.HasAlternativePathSearch() && wants_alternatives)
    {
        routes = algorithms.AlternativePathSearch({snapped_phantoms[0], snapped_phantoms[1]},
                                                  number_of_alternatives);
    }
    else if (2 == snapped_phantoms.size() && algorithms.HasDirectShortestPathSearch())
    {
        routes = algorithms.DirectShortestPathSearch({snapped_phantoms[0], snapped_phantoms[1]});
    }
    else
    {
        routes =
            algorithms.ShortestPathSearch(snapped_phantoms, route_parameters.continue_straight);
    }

    if (restrictions.exhausted)
        return Error("TooBig",
                     "Dynamic exclusion search budget exceeded; no partial route returned.",
                     result);

    // The post condition for all path searches is we have at least one route in our result.
    // This route might be invalid by means of INVALID_EDGE_WEIGHT as shortest path weight.
    BOOST_ASSERT(!routes.routes.empty());

    // we can only know this after the fact, different SCC ids still
    // allow for connection in one direction.

    if (routes.routes[0].is_valid())
    {
        // A leg that begins and ends on one plaza is a case the mesh answers badly, and
        // the geodesic across the plaza is worked out from the polygon instead.  Done
        // before the legs are collapsed, so that each leg is still one pair of the
        // coordinates that were asked for.
        std::vector<PhantomNodeCandidates *> waypoints;
        waypoints.reserve(snapped_phantoms.size());
        for (auto &candidates : snapped_phantoms)
        {
            waypoints.push_back(&candidates);
        }
        for (auto &route : routes.routes)
        {
            if (route.is_valid())
            {
                if (!restrictions.enabled())
                    area::useGeodesicWhereShorter(facade, route, waypoints);
            }
        }

        auto collapse_legs = !route_parameters.waypoints.empty();
        if (collapse_legs)
        {
            std::vector<bool> waypoint_legs(route_parameters.coordinates.size(), false);
            std::for_each(route_parameters.waypoints.begin(),
                          route_parameters.waypoints.end(),
                          [&](const std::size_t waypoint_index)
                          {
                              BOOST_ASSERT(waypoint_index < waypoint_legs.size());
                              waypoint_legs[waypoint_index] = true;
                          });
            // First and last coordinates should always be waypoints
            // This gets validated earlier, but double-checking here, jic
            BOOST_ASSERT(waypoint_legs.front());
            BOOST_ASSERT(waypoint_legs.back());
            for (std::size_t i = 0; i < routes.routes.size(); i++)
            {
                routes.routes[i] = CollapseInternalRouteResult(routes.routes[i], waypoint_legs);
            }
        }

        if (restrictions.enabled())
        {
            for (const auto &route : routes.routes)
                for (std::size_t leg = 0; leg < route.unpacked_path_segments.size(); ++leg)
                {
                    const auto &endpoints = route.leg_endpoints[leg];
                    const auto source = route.source_traversed_in_reverse[leg]
                                            ? endpoints.source_phantom.reverse_segment_id
                                            : endpoints.source_phantom.forward_segment_id;
                    const auto target = route.target_traversed_in_reverse[leg]
                                            ? endpoints.target_phantom.reverse_segment_id
                                            : endpoints.target_phantom.forward_segment_id;
                    if ((source.enabled && facade.ExcludeNode(source.id)) ||
                        (target.enabled && facade.ExcludeNode(target.id)))
                        return Error(
                            "NoRoute", "Excluded endpoint segment in candidate route.", result);
                    auto previous = dynamic::point(endpoints.source_phantom.location);
                    for (const auto &segment : route.unpacked_path_segments[leg])
                    {
                        if (facade.ExcludeNode(segment.from_edge_based_node))
                            return Error("NoRoute", "Excluded segment in candidate route.", result);
                        const auto next = dynamic::point(coordinateOf(facade, segment));
                        for (const auto &ring : restrictions.polygons)
                            if (dynamic::intersects(ring, previous, next))
                                return Error(
                                    "NoRoute", "Polygon intersects candidate route.", result);
                        previous = next;
                    }
                    for (const auto &ring : restrictions.polygons)
                        if (dynamic::intersects(
                                ring, previous, dynamic::point(endpoints.target_phantom.location)))
                            return Error("NoRoute", "Polygon intersects candidate route.", result);
                }
        }
        route_api.MakeResponse(routes, snapped_phantoms, result);
    }
    else
    {
        const auto all_in_same_component =
            [](const std::vector<PhantomNodeCandidates> &waypoint_candidates)
        {
            return std::any_of(
                waypoint_candidates.front().begin(),
                waypoint_candidates.front().end(),
                // For each of the first possible phantoms, check if all other
                // positions in the list have a phantom from the same component.
                [&](const PhantomNode &phantom)
                {
                    const auto component_id = phantom.component.id;
                    return std::all_of(
                        std::next(waypoint_candidates.begin()),
                        std::end(waypoint_candidates),
                        [component_id](const PhantomNodeCandidates &candidates)
                        { return candidatesHaveComponent(candidates, component_id); });
                });
        };

        if (!all_in_same_component(snapped_phantoms))
        {
            return Error("NoRoute", "Impossible route between points", result);
        }
        else
        {
            return Error("NoRoute", "No route found between points", result);
        }
    }

    return Status::Ok;
}
} // namespace osrm::engine::plugins
