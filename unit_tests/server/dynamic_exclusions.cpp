#include "server/api/json_parameters_parser.hpp"
#include "server/api/parameters_parser.hpp"
#include "engine/api/route_parameters.hpp"

#include <boost/test/unit_test.hpp>

BOOST_AUTO_TEST_SUITE(dynamic_exclusion_parser)
BOOST_AUTO_TEST_CASE(url_rings_are_preserved)
{
    const auto parsed = osrm::server::api::parseParameters<osrm::engine::api::RouteParameters>(
        "1,2;3,4?exclude_polygons=0.1,0.2;0.2,0.2;0.2,0.3&exclude=steps,ferry");
    BOOST_REQUIRE(parsed);
    BOOST_REQUIRE_EQUAL(parsed->exclude_polygons.size(), 1);
    BOOST_CHECK_EQUAL(parsed->exclude_polygons.front().size(), 3);
    BOOST_CHECK_EQUAL(parsed->exclude.size(), 2);
}
BOOST_AUTO_TEST_CASE(json_rings_are_preserved)
{
    std::string error;
    const auto parsed = osrm::server::api::parseJSONParameters<osrm::engine::api::RouteParameters>(
        R"({"coordinates":[[0,0],[1,1]],"exclude_polygons":[[[0.1,0.2],[0.2,0.2],[0.2,0.3]]],"exclude":["steps","ferry"]})",
        error);
    BOOST_REQUIRE_MESSAGE(parsed, error);
    BOOST_REQUIRE_EQUAL(parsed->exclude_polygons.size(), 1);
    BOOST_CHECK_EQUAL(parsed->exclude_polygons.front().size(), 3);
    BOOST_CHECK_EQUAL(parsed->exclude.size(), 2);
}
BOOST_AUTO_TEST_CASE(reject_malformed_or_holey_coordinates)
{
    std::string error;
    const auto parsed = osrm::server::api::parseJSONParameters<osrm::engine::api::RouteParameters>(
        R"({"coordinates":[[0,0],[1,1]],"exclude_polygons":[[[0,0,9],[1,0],[1,1]]]})", error);
    BOOST_CHECK(!parsed);
    BOOST_CHECK(!error.empty());
}
BOOST_AUTO_TEST_SUITE_END()
