#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/generators/catch_generators_range.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Feature/NestedInfill/NestedInfill.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/libslic3r.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <numeric>
#include <utility>
#include <vector>

using namespace Slic3r;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

ExPolygon rectangle(double x0, double y0, double x1, double y1)
{
    return ExPolygon(Polygon{ { scaled<coord_t>(x0), scaled<coord_t>(y0) }, { scaled<coord_t>(x1), scaled<coord_t>(y0) },
                              { scaled<coord_t>(x1), scaled<coord_t>(y1) }, { scaled<coord_t>(x0), scaled<coord_t>(y1) } });
}

ExPolygon circle(double x, double y, double radius)
{
    Polygon out;
    for (int i = 0; i < 180; ++ i)
        out.points.emplace_back(scaled<coord_t>(x + radius * std::cos(i * PI / 90.)), scaled<coord_t>(y + radius * std::sin(i * PI / 90.)));
    return ExPolygon(out);
}

// A body sliced into layers of one height, from its outline at a height.
struct Body
{
    std::vector<ExPolygons>     slices;
    std::vector<NestedInfillLayer> layers;
    double                      layer_height;

    Body(double height, double layer_height, const std::function<ExPolygons(double z)> &outline) : layer_height(layer_height)
    {
        const int count = int(std::round(height / layer_height));
        for (int i = 0; i < count; ++ i)
            slices.emplace_back(outline((i + 0.5) * layer_height));
        for (int i = 0; i < count; ++ i)
            layers.push_back({ &slices[i], i * layer_height, (i + 1) * layer_height });
    }
    size_t layer_at(double z) const { return size_t(z / layer_height); }
};

Body cube(double size, double layer_height) { return Body(size, layer_height, [size](double) { return ExPolygons{ rectangle(0, 0, size, size) }; }); }

NestedInfillParams params(double rounding = 0.)
{
    NestedInfillParams out;
    out.offset          = 10.;
    out.min_width       = 1.8;
    out.rounding = rounding;
    return out;
}

double area_mm2(const ExPolygons &area) { return Slic3r::area(area) * SCALING_FACTOR * SCALING_FACTOR; }

double volume(const std::vector<ExPolygons> &cavities, double layer_height)
{
    return std::accumulate(cavities.begin(), cavities.end(), 0., [=](double v, const ExPolygons &c) { return v + area_mm2(c) * layer_height; });
}

} // namespace

TEST_CASE("The core keeps its offset from every surface", "[NestedInfill]")
{
    const Body                    body     = cube(60., 0.5);
    const std::vector<ExPolygons> cavities = compute_core_cavities(body.layers, params());
    REQUIRE(cavities.size() == body.layers.size());

    CHECK(cavities[body.layer_at(9.75)].empty());
    CHECK(cavities[body.layer_at(50.25)].empty());
    for (double z : { 10.25, 30.25, 49.75 }) {
        const ExPolygons &core = cavities[body.layer_at(z)];
        REQUIRE(core.size() == 1);
        CHECK_THAT(area_mm2(core), WithinRel(1600., 0.001));
    }
}

TEST_CASE("The core keeps its offset from a hole and from a step", "[NestedInfill]")
{
    // A blind hole of 10 mm diameter from the top down to 40 mm.
    const Body body(100., 0.5, [](double z) {
        ExPolygon outline = rectangle(0, 0, 80, 80);
        if (z > 40.) {
            outline.holes.emplace_back(circle(40, 40, 5).contour);
            outline.holes.front().reverse();
        }
        return ExPolygons{ outline };
    });
    const std::vector<ExPolygons> cavities = compute_core_cavities(body.layers, params());

    for (double z : { 35.25, 60.25 }) {
        const double below = std::max(0., 40. - (z + 0.25));
        const double reach = 5. + std::sqrt(100. - below * below);
        const ExPolygons &core = cavities[body.layer_at(z)];
        CHECK(intersection_ex(core, ExPolygons{ circle(40, 40, reach - 0.05) }).empty());
        // Not much farther than the offset either.
        CHECK_FALSE(intersection_ex(core, ExPolygons{ circle(40, 40, reach + 0.4) }).empty());
    }
    // More than the offset below the hole the core is whole.
    CHECK(cavities[body.layer_at(29.25)].front().holes.empty());
}

TEST_CASE("The core of a cube is one area on every layer", "[NestedInfill]")
{
    const Body                    body     = cube(80., 0.5);
    const std::vector<ExPolygons> cavities = compute_core_cavities(body.layers, params());
    CHECK(std::all_of(cavities.begin(), cavities.end(), [](const ExPolygons &c) { return c.size() <= 1; }));
    CHECK_THAT(volume(cavities, body.layer_height), WithinRel(60. * 60. * 60., 0.01));
}

TEST_CASE("A rounded core rounds the edges and corners of the core", "[NestedInfill]")
{
    const double                  radius   = GENERATE(5., 15.);
    CAPTURE(radius);
    const Body                    body     = cube(80., 0.5);
    const std::vector<ExPolygons> sharp    = compute_core_cavities(body.layers, params());
    const std::vector<ExPolygons> rounded  = compute_core_cavities(body.layers, params(radius));
    REQUIRE(rounded.size() == body.layers.size());
    for (size_t i = 0; i < rounded.size(); ++ i) {
        INFO("layer " << i);
        // Never outside the core that follows the surface.
        REQUIRE(area_mm2(diff_ex(rounded[i], sharp[i])) < 0.05);
        REQUIRE(rounded[i].size() <= 1);
    }
    // Half way up, the square of 60 mm loses its four corners to quarter circles of the radius.
    const double middle = 60. * 60. - (4. - PI) * radius * radius;
    CHECK_THAT(area_mm2(rounded[body.layer_at(40.25)]), WithinRel(middle, 0.01));
    // Near the floor the core is rounded upwards too, so it is smaller there than half way up.
    CHECK(area_mm2(rounded[body.layer_at(10.25 + 0.2 * radius)]) < 0.95 * middle);
    CHECK_FALSE(rounded[body.layer_at(10.25 + 0.2 * radius)].empty());
    // The volume of a 60 mm cube rounded by the radius: a smaller box grown by a ball.
    const double inner       = 60. - 2. * radius;
    const double rounded_box = inner * inner * inner + 6. * inner * inner * radius + 3. * PI * sqr(radius) * inner + 4. / 3. * PI * radius * sqr(radius);
    CHECK_THAT(volume(rounded, body.layer_height), WithinRel(rounded_box, 0.02));
}

TEST_CASE("A core rounded by 0 follows the surface", "[NestedInfill]")
{
    const Body                    body    = cube(60., 0.5);
    const std::vector<ExPolygons> sharp   = compute_core_cavities(body.layers, params());
    const std::vector<ExPolygons> rounded = compute_core_cavities(body.layers, params(0.));
    for (size_t i = 0; i < sharp.size(); ++ i)
        REQUIRE_THAT(area_mm2(sharp[i]), WithinAbs(area_mm2(rounded[i]), 1e-6));
}

namespace {

// A body 2 * half_width mm wide in both directions, solid where the function is positive. Its outlines have steps of 1 mm, like
// those of a coarse mesh.
Body implicit_solid(double half_width, double height, double layer_height, const std::function<double(double x, double y, double z)> &solid)
{
    return Body(height, layer_height, [&](double z) {
        ExPolygons strips;
        for (double x = - half_width; x < half_width - EPSILON; x += 1.) {
            double     from   = 0.;
            bool       inside = false;
            const auto close  = [&](double to) { strips.emplace_back(rectangle(x - 0.01, from, x + 1.01, to)); };
            for (double y = - half_width; y < half_width + EPSILON; y += 0.25) {
                const bool here = y < half_width - EPSILON && solid(x + 0.5, y + 0.125, z) > 0.;
                if (here && ! inside)
                    from = y;
                else if (! here && inside)
                    close(y);
                inside = here;
            }
        }
        // Without parts and gaps no printer could make.
        return opening_ex(closing_ex(strips, scaled<float>(0.2)), scaled<float>(0.2));
    });
}

struct HardShape
{
    const char *name;
    double      offset;
    double      half_width;
    double      height;
    double      (*solid)(double x, double y, double z);
};

const HardShape hard_shapes[] = {
    // The roofs of the core meet along a line that sags in the middle.
    { "saddle", 8., 45., 100., [](double x, double y, double z) { return 70. + (x * x - y * y) / 70. - z; } },
    // Hills and dips in both directions.
    { "egg crate", 6., 50., 90., [](double x, double y, double z) { return 70. + 12. * std::cos(x / 7.) * std::cos(y / 9.) - z; } },
    // Slots of different depths crossing at odd angles, so that three and more roofs meet in one place.
    { "crossing slots", 6., 45., 100., [](double x, double y, double z) {
        const auto slot = [=](double angle, double shift, double depth) { return std::abs(x * std::cos(angle) + y * std::sin(angle) - shift) < 1.5 && z > depth; };
        return slot(0.1, 4., 80.) || slot(1.3, -7., 70.) || slot(2.4, 10., 86.) ? -1. : 1.; } },
    // Blind holes of different depths from above.
    { "blind holes", 6., 45., 100., [](double x, double y, double z) {
        for (int i = -1; i <= 1; ++ i)
            for (int j = -1; j <= 1; ++ j)
                if (std::hypot(x - 28. * i, y - 28. * j) < 2.5 && z > 45. + 7. * (i + 1) + 11. * (j + 1))
                    return -1.;
        return 1.; } },
    // A ring with battlements, so that the ribs between the roofs go around in a circle.
    { "crown", 6., 60., 90., [](double x, double y, double z) {
        const double r = std::hypot(x, y);
        return r < 59. && r > 33. && (z < 55. || std::cos(5. * std::atan2(y, x)) > -0.9) ? 1. : -1.; } },
    // Leaning over, so that the core has a ceiling all along one side.
    { "leaning tower", 6., 60., 90., [](double x, double y, double z) { return 20. - std::max(std::abs(x - 0.7 * (z - 45.)), std::abs(y)); } },
    // Branches and joins in all directions, with saddles everywhere.
    { "gyroid", 3., 45., 90., [](double x, double y, double z) {
        const double k = 2. * PI / 60.;
        return std::sin(k * x) * std::cos(k * y) + std::sin(k * y) * std::cos(k * z) + std::sin(k * z) * std::cos(k * x) + 0.2; } },
    // Round voids in the middle of it.
    { "voids", 6., 45., 100., [](double x, double y, double z) {
        return std::min(std::sqrt(x * x + y * y + (z - 55.) * (z - 55.)) - 7., std::sqrt((x - 25.) * (x - 25.) + (y + 20.) * (y + 20.) + (z - 70.) * (z - 70.)) - 4.); } },
    // The shell of a stellarator with ports: a twisted ring, hollow all around, and pierced by holes into the hollow.
    { "stellarator", 1.5, 60., 48., [](double x, double y, double z) {
        const double around = std::atan2(y, x), r = std::hypot(x, y) - 35., h = z - 24., turn = 1.5 * around;
        const double size = std::hypot((r * std::cos(turn) + h * std::sin(turn)) / 22., (h * std::cos(turn) - r * std::sin(turn)) / 16.);
        const bool   port = std::abs(std::remainder(around, PI / 3.)) * 35. < 4. && std::abs(h) < 4.;
        return size < 1. && size > 0.6 && ! port ? 1. : -1.; } },
    // Separate parts next to each other, some too small for a core.
    { "islands", 2.5, 45., 40., [](double x, double y, double z) {
        return std::max({ 18. - std::hypot(std::hypot(x + 22., y + 20.), z - 18.), 15. - 0.4 * z - std::hypot(x - 25., y + 22.),
                          std::min(8. - std::abs(y - 25.), 34. - std::abs(x)), 2. - std::hypot(x, y) }); } },
};

// Whether the cavities keep the offset from every surface in all directions, up to 0.1 mm.
bool keeps_offset(const Body &body, const std::vector<ExPolygons> &cavities, double offset)
{
    for (size_t i = 0; i < cavities.size(); i += 7)
        for (size_t j = 0; j < cavities.size() && ! cavities[i].empty(); ++ j) {
            const NestedInfillLayer &a = body.layers[i], &b = body.layers[j];
            const double          gap = std::max({ 0., a.bottom_z - b.print_z, b.bottom_z - a.print_z });
            if (gap < offset - 0.1 &&
                area_mm2(diff_ex(cavities[i], offset_ex(body.slices[j], - scaled<float>(std::sqrt(offset * offset - gap * gap) - 0.1), jtRound, scaled<double>(0.02)))) > 0.01)
                return false;
        }
    return true;
}

} // namespace

TEST_CASE("The core of a complex shape keeps its offset from every surface", "[NestedInfill]")
{
    const HardShape shape  = GENERATE(from_range(std::begin(hard_shapes), std::end(hard_shapes)));
    const double    radius = GENERATE(0., 10.);
    CAPTURE(shape.name, radius);
    const Body      body   = implicit_solid(shape.half_width, shape.height, 0.5, shape.solid);
    NestedInfillParams core   = params(radius);
    core.offset = shape.offset;
    const std::vector<ExPolygons> cavities = compute_core_cavities(body.layers, core);
    CHECK(keeps_offset(body, cavities, shape.offset));
    for (const ExPolygons &layer : cavities)
        REQUIRE_THAT(area_mm2(union_ex(layer)), WithinAbs(area_mm2(layer), 0.05));
}

TEST_CASE("An object just thick enough has a core that holds its walls", "[NestedInfill]")
{
    // The offset on both sides and the narrowest core leave 21.8 mm.
    const double width = GENERATE(19.9, 20., 20.1, 21.7, 21.75, 21.85, 22., 23.);
    CAPTURE(width);
    const Body                    body(60., 0.3, [width](double) { return ExPolygons{ rectangle(0, 0, 80, width) }; });
    const std::vector<ExPolygons> cavities = compute_core_cavities(body.layers, params());
    CHECK((volume(cavities, body.layer_height) > 0.) == (width > 21.8));
    for (const ExPolygons &layer : cavities)
        for (const ExPolygon &cavity : layer)
            REQUIRE(area_mm2(diff_ex(ExPolygons{ cavity }, opening_ex(ExPolygons{ cavity }, scaled<float>(0.4)))) < 0.01);
}

TEST_CASE("The core of a tapering object ends where it gets too thin", "[NestedInfill]")
{
    // The wedge is about 30 mm thick where it is thickest, so the offset and the radius together must stay below 15 mm.
    const double radius = GENERATE(0., 4.);
    CAPTURE(radius);
    // A wedge 40 mm wide at the bottom and at one end, thinner to the top and to the other end.
    const Body body(80., 0.5, [](double z) {
        const double w = 20. * (1. - z / 100.);
        return ExPolygons{ ExPolygon(Polygon{ { scaled<coord_t>(0.), scaled<coord_t>(-w) }, { scaled<coord_t>(100.), scaled<coord_t>(-0.4 * w) },
                                              { scaled<coord_t>(100.), scaled<coord_t>(0.4 * w) }, { scaled<coord_t>(0.), scaled<coord_t>(w) } }) };
    });
    const NestedInfillParams         core     = params(radius);
    const std::vector<ExPolygons> cavities = compute_core_cavities(body.layers, core);
    CHECK(volume(cavities, body.layer_height) > 100.);
    CHECK(keeps_offset(body, cavities, core.offset));
    for (const ExPolygons &layer : cavities)
        CHECK(intersection_ex(layer, ExPolygons{ rectangle(80., -20., 100., 20.) }).empty());
}

TEST_CASE("Awkward offsets still give a valid core", "[NestedInfill]")
{
    const double offset = GENERATE(0., 0.01, 0.3, 1. / 3., 7.7777, 29., 29.2, 1000.);
    const double radius = GENERATE(0., 3.);
    CAPTURE(offset, radius);
    const Body      body    = cube(60., 0.3);
    NestedInfillParams awkward = params(radius);
    awkward.offset = offset;
    const std::vector<ExPolygons> cavities = compute_core_cavities(body.layers, awkward);
    REQUIRE(cavities.size() == body.layers.size());
    CHECK((volume(cavities, body.layer_height) > 0.) == (60. - 2. * (offset + radius) > 1.8));
    for (size_t i = 0; i < cavities.size(); ++ i)
        REQUIRE(area_mm2(diff_ex(cavities[i], offset_ex(body.slices[i], - scaled<float>(offset - 0.02)))) < 0.01);
}

TEST_CASE("The core follows layers of varying height", "[NestedInfill]")
{
    const double radius = GENERATE(0., 10.);
    CAPTURE(radius);
    // As adaptive layers make them, from a 60 mm cube.
    const Body                  coarse = cube(60., 0.5);
    std::vector<ExPolygons>     slices;
    std::vector<NestedInfillLayer> layers;
    for (double z = 0.; z < 60. - EPSILON;) {
        const double height = std::min(60. - z, 0.2 + 0.12 * (1. + std::sin(z)));
        layers.push_back({ &coarse.slices[coarse.layer_at(std::min(59.9, z + 0.5 * height))], z, z + height });
        z += height;
    }
    const std::vector<ExPolygons> cavities = compute_core_cavities(layers, params(radius));
    REQUIRE(cavities.size() == layers.size());
    for (size_t i = 0; i < layers.size(); ++ i) {
        INFO("layer " << i);
        const bool deep = layers[i].bottom_z > 10. - 1e-3 && layers[i].print_z < 50. + 1e-3;
        if (! deep)
            REQUIRE(cavities[i].empty());
        REQUIRE(area_mm2(diff_ex(cavities[i], ExPolygons{ rectangle(10., 10., 50., 50.) })) < 0.01);
    }
    CHECK(std::any_of(cavities.begin(), cavities.end(), [](const ExPolygons &c) { return ! c.empty(); }));
}

TEST_CASE("An empty layer splits the core", "[NestedInfill]")
{
    // Two blocks standing on top of each other with nothing in between.
    const Body body(100., 0.5, [](double z) { return z > 49. && z < 51. ? ExPolygons{} : ExPolygons{ rectangle(0, 0, 60, 60) }; });
    const std::vector<ExPolygons> cavities = compute_core_cavities(body.layers, params());
    CHECK_FALSE(cavities[body.layer_at(38.)].empty());
    CHECK(cavities[body.layer_at(40.)].empty());
    CHECK(cavities[body.layer_at(60.)].empty());
    CHECK_FALSE(cavities[body.layer_at(62.)].empty());
    CHECK(compute_core_cavities({}, params(5.)).empty());
}
