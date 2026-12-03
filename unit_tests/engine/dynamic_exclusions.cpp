#include "engine/dynamic_exclusions.hpp"
#include "engine/dynamic_exclusion_geometry.hpp"

#include <boost/test/unit_test.hpp>

BOOST_AUTO_TEST_SUITE(dynamic_exclusions)
BOOST_AUTO_TEST_CASE(closed_boundary_and_crossing)
{
    const osrm::engine::dynamic::Ring ring{{0, 0}, {10, 0}, {10, 10}, {0, 10}};
    BOOST_CHECK(osrm::engine::dynamic::validRing(ring));
    BOOST_CHECK(osrm::engine::dynamic::contains(ring, {5, 5}));
    BOOST_CHECK(osrm::engine::dynamic::contains(ring, {0, 5}));
    BOOST_CHECK(!osrm::engine::dynamic::contains(ring, {-1, 5}));
    BOOST_CHECK(osrm::engine::dynamic::intersects(ring, {-1, 5}, {11, 5}));
    BOOST_CHECK(osrm::engine::dynamic::intersects(ring, {-1, -1}, {0, 0}));
    BOOST_CHECK(!osrm::engine::dynamic::intersects(ring, {-1, -1}, {11, -1}));
}
BOOST_AUTO_TEST_CASE(invalid_and_concave_rings)
{
    BOOST_CHECK(!osrm::engine::dynamic::validRing({{0, 0}, {10, 10}, {0, 10}, {10, 0}}));
    BOOST_CHECK(!osrm::engine::dynamic::validRing({{0, 0}, {5, 0}, {10, 0}}));
    BOOST_CHECK(!osrm::engine::dynamic::validRing({{0, 0}, {10, 0}, {10, 0}, {0, 10}}));
    const osrm::engine::dynamic::Ring ring{{0, 0}, {10, 0}, {10, 4}, {4, 4}, {4, 10}, {0, 10}};
    BOOST_CHECK(osrm::engine::dynamic::validRing(ring));
    BOOST_CHECK(!osrm::engine::dynamic::contains(ring, {7, 7}));
    BOOST_CHECK(osrm::engine::dynamic::contains(ring, {2, 7}));
}
BOOST_AUTO_TEST_CASE(request_scope_does_not_leak)
{
    osrm::engine::dynamic::Restrictions a, b;
    a.mask = 1;
    b.mask = 2;
    BOOST_CHECK(osrm::engine::dynamic::active == nullptr);
    {
        osrm::engine::dynamic::Scope outer(a);
        BOOST_CHECK(osrm::engine::dynamic::active == &a);
        {
            osrm::engine::dynamic::Scope inner(b);
            BOOST_CHECK(osrm::engine::dynamic::active == &b);
        }
        BOOST_CHECK(osrm::engine::dynamic::active == &a);
    }
    BOOST_CHECK(osrm::engine::dynamic::active == nullptr);
}
BOOST_AUTO_TEST_CASE(affected_cells_descend_to_safe_level)
{
    struct Partition
    {
        unsigned GetCell(unsigned level, unsigned) const { return level == 2 ? 0u : 1u; }
    } partition;
    osrm::engine::dynamic::Restrictions request;
    request.mask = 1;
    osrm::engine::dynamic::CellClasses classes{{}, {0, 0}, {1}};
    request.cell_classes = &classes;
    request.affected_cells.resize(3);
    osrm::engine::dynamic::Scope scope(request);
    BOOST_CHECK_EQUAL(osrm::engine::dynamic::queryLevel(2, 42, partition), 1);
    request.affected_cells[1].insert(1);
    BOOST_CHECK_EQUAL(osrm::engine::dynamic::queryLevel(2, 42, partition), 0);
}
BOOST_AUTO_TEST_SUITE_END()
