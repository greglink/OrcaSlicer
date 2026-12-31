#include <catch2/catch_message.hpp>
#include <catch2/catch_test_macros.hpp>
#include <catch2/generators/catch_generators.hpp>
#include <catch2/matchers/catch_matchers.hpp>
#include <catch2/matchers/catch_matchers_floating_point.hpp>

#include "test_helpers.hpp"

#include "libslic3r/BoundingBox.hpp"
#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/Config.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/ExtrusionEntity.hpp"
#include "libslic3r/ExtrusionEntityCollection.hpp"
#include "libslic3r/GCode/GCodeProcessor.hpp"
#include "libslic3r/Layer.hpp"
#include "libslic3r/libslic3r.h"
#include "libslic3r/Line.hpp"
#include "libslic3r/Model.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/Polygon.hpp"
#include "libslic3r/Polyline.hpp"
#include "libslic3r/Print.hpp"
#include "libslic3r/PrintBase.hpp"
#include "libslic3r/PrintConfig.hpp"
#include "libslic3r/Surface.hpp"
#include "libslic3r/SurfaceCollection.hpp"
#include "libslic3r/TriangleMesh.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <initializer_list>
#include <limits>
#include <set>
#include <string>
#include <utility>
#include <vector>

using namespace Slic3r;
using Catch::Matchers::WithinAbs;
using Catch::Matchers::WithinRel;

namespace {

constexpr double cube_size    = 60.;
constexpr double layer_height = 0.3;
constexpr double core_offset  = 10.;

// 2 walls and 15% rectilinear infill, with nested infill enabled and an empty core.
DynamicPrintConfig core_config(std::initializer_list<ConfigBase::SetDeserializeItem> extra = {}, DynamicPrintConfig config = DynamicPrintConfig::full_print_config())
{
    config.set_deserialize_strict({
        { "layer_height", layer_height }, { "initial_layer_print_height", layer_height },
        { "wall_loops", 2 }, { "top_shell_layers", 3 }, { "bottom_shell_layers", 3 },
        { "top_shell_thickness", 0 }, { "bottom_shell_thickness", 0 },
        { "sparse_infill_density", "15%" }, { "sparse_infill_pattern", "rectilinear" },
        { "nested_infill", 1 }, { "nested_infill_depth", core_offset }, { "nested_infill_wall_loops", 1 },
        { "nested_infill_density", "0%" }, { "nested_infill_pattern", "rectilinear" } });
    if (extra.size() > 0)
        config.set_deserialize_strict(extra);
    return config;
}

void slice_cube(Print &print, std::initializer_list<ConfigBase::SetDeserializeItem> extra = {})
{
    Test::init_and_process_print({ Test::cube(cube_size) }, print, core_config(extra));
}

const Layer &layer_at(const Print &print, double z)
{
    const Layer *layer = print.objects().front()->get_layer_at_printz(z, 0.6 * layer_height);
    REQUIRE(layer != nullptr);
    return *layer;
}

Polylines extrusions(const LayerRegion &region, ExtrusionRole role)
{
    Polylines out;
    const auto add = [&out, role](const ExtrusionPath &path) {
        if (path.role() == role)
            out.emplace_back(path.polyline.to_polyline());
    };
    for (const ExtrusionEntityCollection *collection : { &region.perimeters, &region.fills })
        for (const ExtrusionEntity *entity : collection->flatten().entities) {
            if (const auto *loop = dynamic_cast<const ExtrusionLoop*>(entity))
                std::for_each(loop->paths.begin(), loop->paths.end(), add);
            else if (const auto *multi_path = dynamic_cast<const ExtrusionMultiPath*>(entity))
                std::for_each(multi_path->paths.begin(), multi_path->paths.end(), add);
            else if (const auto *path = dynamic_cast<const ExtrusionPath*>(entity))
                add(*path);
        }
    return out;
}

Polylines extrusions(const Layer &layer, ExtrusionRole role)
{
    Polylines out;
    for (const LayerRegion *region : layer.regions())
        append(out, extrusions(*region, role));
    return out;
}

double length_in(const Polylines &lines, const ExPolygons &area) { return unscaled<double>(total_length(intersection_pl(lines, to_polygons(area)))); }

// Length of the solid infill of a region.
double solid_in(const LayerRegion &region)
{
    double out = 0.;
    for (ExtrusionRole role : { erSolidInfill, erTopSolidInfill, erBottomSurface, erBridgeInfill, erInternalBridgeInfill })
        out += unscaled<double>(total_length(extrusions(region, role)));
    return out;
}

// Part of the layer between two depths below its outline.
ExPolygons ring(const Layer &layer, double from, double to)
{
    return diff_ex(offset_ex(layer.lslices, - scaled<float>(from)), offset_ex(layer.lslices, - scaled<float>(to)));
}

// Extrusion length of a role between two depths below the outline of the layer.
double length_between(const Layer &layer, ExtrusionRole role, double from, double to) { return length_in(extrusions(layer, role), ring(layer, from, to)); }

// Length of the solid infill in the middle of the layer, up to the sides of the core of a cube.
double length_in_core_area(const Layer &layer)
{
    double out = 0.;
    for (ExtrusionRole role : { erSolidInfill, erTopSolidInfill, erBottomSurface, erBridgeInfill, erInternalBridgeInfill })
        out += length_between(layer, role, core_offset, cube_size);
    return out;
}

const LayerRegion *core_of(const Layer &layer)
{
    for (const LayerRegion *region : layer.regions())
        if (region->region().is_core())
            return region;
    return nullptr;
}

// Largest distance from the points of the infill within 1 mm of the lines to the nearest of them, unscaled. Leaves out the
// points off the corners of the lines, which are farther away.
double distance_of_ends(const Polylines &infill, const Lines &lines)
{
    double out = 0.;
    for (const Polyline &polyline : infill)
        for (const Point &point : polyline.points) {
            double nearest = std::numeric_limits<double>::max(), corner = nearest;
            for (const Line &line : lines) {
                nearest = std::min(nearest, unscaled<double>(line.distance_to(point)));
                corner  = std::min(corner, unscaled<double>((line.a - point).cast<double>().norm()));
            }
            if (nearest < 1. && corner > nearest + 0.01)
                out = std::max(out, nearest);
        }
    return out;
}

// Filaments extruding on the layer at a height of the cube, up to 9 mm deep and from the outermost core wall on.
std::pair<std::set<int>, std::set<int>> filaments_around_and_in_core(Print &print, double height = 0.5 * cube_size)
{
    GCodeProcessorResult result;
    Test::gcode(print, &result);
    const double z = layer_at(print, height).print_z;
    BoundingBoxf outline;
    const auto   each_extrusion = [&result, z](const auto &fn) {
        for (const GCodeProcessorResult::MoveVertex &move : result.moves)
            if (move.type == EMoveType::Extrude && std::abs(move.position.z() - z) < 0.01 && move.extrusion_role != erWipeTower && move.extrusion_role != erCustom)
                fn(move, Vec2d(move.position.x(), move.position.y()));
    };
    each_extrusion([&outline](const auto &move, const Vec2d &point) { if (move.extrusion_role == erExternalPerimeter) outline.merge(point); });
    std::pair<std::set<int>, std::set<int>> out;
    each_extrusion([&outline, &out](const auto &move, const Vec2d &point) {
        const double depth = std::min((point - outline.min).minCoeff(), (outline.max - point).minCoeff());
        // The outermost core wall, 9.9 mm deep, overlaps the infill around it, whose connections run next to it.
        if (depth < 9.)
            out.first.insert(move.extruder_id);
        else if (depth > 9.8)
            out.second.insert(move.extruder_id);
    });
    return out;
}

} // namespace

TEST_CASE("An empty core has no infill and the infill around it goes on", "[NestedInfill]")
{
    Print print;
    slice_cube(print);
    const Layer &middle = layer_at(print, 0.5 * cube_size);
    CHECK(length_between(middle, erInternalInfill, 12., 60.) == 0.);
    CHECK(length_between(middle, erInternalInfill, 2., 8.) > 100.);
}

TEST_CASE("A core is filled at its own density", "[NestedInfill]")
{
    Print print;
    slice_cube(print, { { "nested_infill_density", "10%" } });
    const Layer &middle = layer_at(print, 0.5 * cube_size);
    const double inside = length_between(middle, erInternalInfill, 13., 60.) / unscaled<double>(unscaled<double>(area(ring(middle, 13., 60.))));
    const double around = length_between(middle, erInternalInfill, 3., 8.) / unscaled<double>(unscaled<double>(area(ring(middle, 3., 8.))));
    CHECK(inside > 0.);
    // 10% inside, 15% around.
    CHECK_THAT(inside / around, WithinRel(10. / 15., 0.15));
}

TEST_CASE("The lowest and the uppermost layers of a core are solid", "[NestedInfill]")
{
    // However many shells the object has of its own.
    const int shell_layers = GENERATE(1, 2, 4);
    const int object_shells = GENERATE(0, 5);
    CAPTURE(shell_layers, object_shells);
    Print print;
    slice_cube(print, { { "nested_infill_solid_layers", shell_layers }, { "nested_infill_density", "10%" }, { "top_shell_layers", object_shells }, { "bottom_shell_layers", object_shells } });
    std::vector<const LayerRegion*> cores;
    for (const Layer *layer : print.objects().front()->layers())
        if (const LayerRegion *core = core_of(*layer); ! core->slices.empty())
            cores.emplace_back(core);
        else if (layer->print_z > 3. && layer->print_z < cube_size - 3.) {
            INFO("z " << layer->print_z);
            REQUIRE(length_in_core_area(*layer) == 0.);
        }
    for (size_t i = 0; i < cores.size(); ++ i) {
        INFO("layer " << i << " of " << cores.size());
        const bool solid = i < size_t(shell_layers) || i + size_t(shell_layers) >= cores.size();
        REQUIRE((solid_in(*cores[i]) > 0.) == solid);
        REQUIRE(extrusions(*cores[i], erInternalInfill).empty() == solid);
        if (solid)
            // Lines 0.45 mm wide over the 40 x 40 mm of the core, but for its walls.
            CHECK(solid_in(*cores[i]) > 0.9 * 40. * 40. / 0.45);
    }
}

TEST_CASE("The solid layers of a core are bridged over the infill below", "[NestedInfill]")
{
    const std::string around = GENERATE("rectilinear", "gyroid", "lightning");
    const bool        filled = GENERATE(false, true);
    CAPTURE(around, filled);
    Print print;
    slice_cube(print, { { "sparse_infill_pattern", around }, { "nested_infill_solid_layers", 3 }, { "nested_infill_density", filled ? "10%" : "0%" } });
    std::vector<const LayerRegion*> cores;
    for (const Layer *layer : print.objects().front()->layers())
        if (const LayerRegion *core = core_of(*layer); ! core->slices.empty())
            cores.emplace_back(core);
    const auto check_shell = [&cores](size_t first) {
        INFO("layer " << first << " of " << cores.size());
        // The bridge spans all of the core.
        CHECK(unscaled<double>(total_length(extrusions(*cores[first], erInternalBridgeInfill))) > 0.9 * 39. * 39. / 0.45);
        CHECK(extrusions(*cores[first], erSolidInfill).empty());
        for (size_t i = first + 1; i < first + 3; ++ i) {
            CHECK(extrusions(*cores[i], erInternalBridgeInfill).empty());
            CHECK_FALSE(extrusions(*cores[i], erSolidInfill).empty());
        }
    };
    check_shell(0);
    if (filled)
        check_shell(cores.size() - 3);
    if (around == "lightning")
        // The trees around the core grow up to its floor.
        CHECK(length_between(*cores.front()->layer()->lower_layer, erInternalInfill, 12., 60.) > 50.);
}

TEST_CASE("A core thinner than its solid layers is solid throughout", "[NestedInfill]")
{
    // 4 mm high between two offsets of 10 mm.
    Print print;
    Test::init_and_process_print({ make_cube(60., 60., 24.) }, print,
        core_config({ { "nested_infill_solid_layers", 8 }, { "nested_infill_density", "10%" } }));
    size_t layers = 0;
    for (const Layer *layer : print.objects().front()->layers())
        if (const LayerRegion *core = core_of(*layer); ! core->slices.empty()) {
            INFO("z " << layer->print_z);
            CHECK(solid_in(*core) > 3000.);
            CHECK(extrusions(*core, erInternalInfill).empty());
            ++ layers;
        }
    CHECK(layers > 8);
}

TEST_CASE("The floor of a core gets solid layers where a height range turns it off", "[NestedInfill]")
{
    Model        model;
    ModelObject *object = model.add_object();
    object->add_instance();
    object->add_volume(make_cube(60., 60., 60.), ModelVolumeType::MODEL_PART, false);
    object->layer_config_ranges[{ 0., 30. }].set_key_value("nested_infill", new ConfigOptionBool(false));
    object->layer_config_ranges[{ 0., 30. }].set_key_value("layer_height", new ConfigOptionFloat(layer_height));
    object->ensure_on_bed();
    Print print;
    print.apply(model, core_config());
    print.process();
    // The range is measured from like any surface, so the core starts the offset above it.
    const PrintObject &po    = *print.objects().front();
    size_t             floor = 0;
    while (floor < po.layer_count() && core_of(*po.get_layer(int(floor)))->slices.empty())
        ++ floor;
    REQUIRE(floor + 2 < po.layer_count());
    CHECK_THAT(po.get_layer(int(floor))->bottom_z(), WithinAbs(30. + core_offset, layer_height));
    const std::vector<double> solid = { length_in_core_area(*po.get_layer(int(floor) - 1)), length_in_core_area(*po.get_layer(int(floor))),
                                        length_in_core_area(*po.get_layer(int(floor) + 1)), length_in_core_area(*po.get_layer(int(floor) + 2)) };
    CAPTURE(solid);
    CHECK(solid[0] == 0.);
    CHECK(solid[1] > 3000.);
    CHECK(solid[2] > 3000.);
    CHECK(solid[3] == 0.);
}

TEST_CASE("No gap is left beside the walls of a core that slopes", "[NestedInfill]")
{
    // A dome and a cone have floors and ceilings of every slope.
    const bool dome = GENERATE(true, false);
    CAPTURE(dome);
    Print print;
    Test::init_and_process_print({ TriangleMesh(dome ? its_make_sphere(30., PI / 60.) : its_make_cone(50., 80.)) }, print,
        core_config({ { "nested_infill_depth", 5 }, { "nested_infill_density", "10%" } }));
    size_t layers = 0;
    for (const Layer *layer : print.objects().front()->layers()) {
        const LayerRegion *core = core_of(*layer);
        if (core == nullptr || core->slices.empty())
            continue;
        ++ layers;
        INFO("z " << layer->print_z);
        for (const Layer *next : { layer->lower_layer, layer->upper_layer }) {
            // What of the space between the core's walls is left open by its solid infill and by the walls and the core of the next layer.
            const ExPolygons inside = diff_ex(to_expolygons(core->slices.surfaces), union_ex(offset(extrusions(*core, erPerimeter), scaled<float>(0.225))));
            ExPolygons       closed = to_expolygons(core_of(*next)->slices.surfaces);
            for (const LayerRegion *region : next->regions())
                append(closed, union_ex(offset(extrusions(*region, erPerimeter), scaled<float>(0.225))));
            for (const Surface &surface : core->fill_surfaces)
                if (surface.is_solid())
                    closed.emplace_back(surface.expolygon);
            REQUIRE(opening_ex(diff_ex(inside, union_ex(closed)), scaled<float>(0.1)).empty());
        }
    }
    CHECK(layers > 100);
}

TEST_CASE("An empty core slices with a warning about its ceiling", "[NestedInfill]")
{
    const std::string density = GENERATE("0%", "10%");
    CAPTURE(density);
    Model              model;
    Print              print;
    DynamicPrintConfig config = core_config({ { "nested_infill_density", density }, { "use_relative_e_distances", 0 } });
    Test::init_print({ Test::cube(cube_size) }, print, model, config);
    std::vector<StringObjectException> warnings;
    CHECK(print.validate(&warnings).string.empty());
    const bool warned = std::any_of(warnings.begin(), warnings.end(), [](const StringObjectException &w) { return w.opt_key == "nested_infill_density"; });
    CHECK(warned == (density == "0%"));

    // It does not matter without a core.
    config.set_deserialize_strict("nested_infill", "0");
    print.apply(model, config);
    warnings.clear();
    CHECK(print.validate(&warnings).string.empty());
    CHECK(std::none_of(warnings.begin(), warnings.end(), [](const StringObjectException &w) { return w.opt_key == "nested_infill_density"; }));
}
TEST_CASE("A core has at least one wall and one solid layer around it", "[NestedInfill]")
{
    Print print;
    slice_cube(print, { { "nested_infill_wall_loops", 0 }, { "nested_infill_solid_layers", 0 } });
    const PrintRegionConfig &config = print.objects().front()->printing_region(1).config();
    CHECK(config.nested_infill_wall_loops.value == 1);
    CHECK(config.nested_infill_solid_layers.value == 1);
    CHECK(print_config_def.get("nested_infill_wall_loops")->min == 1);
    CHECK(print_config_def.get("nested_infill_solid_layers")->min == 1);
}

TEST_CASE("Without a core the infill runs through the middle", "[NestedInfill]")
{
    Print print;
    slice_cube(print, { { "nested_infill", 0 } });
    CHECK(length_between(layer_at(print, 0.5 * cube_size), erInternalInfill, 12., 60.) > 100.);
    CHECK(print.objects().front()->num_printing_regions() == 1);
}

TEST_CASE("A core is printed by a region of its own", "[NestedInfill]")
{
    // With the same infill as around it too.
    const std::string density = GENERATE("0%", "15%");
    Print print;
    slice_cube(print, { { "nested_infill_density", density } });
    const PrintObject &object = *print.objects().front();
    REQUIRE(object.num_printing_regions() == 2);
    CHECK_FALSE(object.printing_region(0).is_core());
    CHECK(object.printing_region(1).is_core());
    CHECK(core_of(layer_at(print, 0.5 * cube_size))->slices.surfaces.size() == 1);
}

TEST_CASE("Changing the core settings reslices the object", "[NestedInfill]")
{
    Model              model;
    Print              print;
    DynamicPrintConfig config = core_config();
    Test::init_print({ Test::cube(cube_size) }, print, model, config);
    print.process();
    const PrintObject &object = *print.objects().front();
    REQUIRE(object.num_printing_regions() == 2);

    const auto [key, value] = GENERATE(table<std::string, std::string>({
        { "nested_infill_depth", "12" }, { "nested_infill_rounding", "5" }, { "nested_infill_wall_loops", "2" }, { "nested_infill_solid_layers", "3" },
        { "top_shell_thickness", "11" }, { "inner_wall_line_width", "0.6" } }));
    INFO(key);
    config.set_deserialize_strict(key, value);
    print.apply(model, config);
    CHECK_FALSE(object.is_step_done(posSlice));

    print.process();
    config.set_deserialize_strict("nested_infill", "0");
    print.apply(model, config);
    print.process();
    CHECK(object.num_printing_regions() == 1);
    CHECK(length_between(layer_at(print, 0.5 * cube_size), erInternalInfill, 12., 60.) > 100.);
}

TEST_CASE("The walls of a core are drawn along its outline", "[NestedInfill]")
{
    Print one, two;
    slice_cube(one);
    slice_cube(two, { { "nested_infill_wall_loops", 2 } });
    const Layer &middle = layer_at(one, 0.5 * cube_size);
    CHECK(length_between(middle, erPerimeter, 9., 11.) > 150.);
    CHECK(length_between(middle, erPerimeter, 12., 60.) == 0.);

    const double one_length = unscaled<double>(total_length(extrusions(*core_of(middle), erPerimeter)));
    const double two_length = unscaled<double>(total_length(extrusions(*core_of(layer_at(two, 0.5 * cube_size)), erPerimeter)));
    CHECK_THAT(two_length, WithinRel(2. * one_length, 0.15));
}

TEST_CASE("The infill on both sides of the core's walls joins them like the walls of the object", "[NestedInfill]")
{
    const int loops = GENERATE(1, 2);
    CAPTURE(loops);
    Print print;
    slice_cube(print, { { "nested_infill_wall_loops", loops }, { "nested_infill_density", "10%" }, { "infill_wall_overlap", "25%" } });
    const Layer       &middle = layer_at(print, 0.5 * cube_size);
    const LayerRegion &core   = *core_of(middle);
    const LayerRegion &around = *middle.regions().front();

    const Lines object_walls = to_lines(extrusions(around, erPerimeter));
    const Lines core_walls   = to_lines(extrusions(core, erPerimeter));
    const Polylines infill_around = extrusions(around, erInternalInfill);
    const Polylines infill_core   = extrusions(core, erInternalInfill);
    REQUIRE_FALSE(infill_core.empty());
    // How far the infill stays from the middle of the nearest wall.
    const double object_joint = distance_of_ends(infill_around, object_walls);
    CHECK(object_joint < 0.45);
    CHECK_THAT(distance_of_ends(infill_around, core_walls), WithinAbs(object_joint, 0.03));
    CHECK_THAT(distance_of_ends(infill_core, core_walls), WithinAbs(object_joint, 0.03));
}

TEST_CASE("The walls, the solid layers and the infill of a core take its filament", "[NestedInfill]")
{
    const bool filled = GENERATE(false, true);
    CAPTURE(filled);
    Print print;
    Test::init_and_process_print({ Test::cube(cube_size) }, print, core_config({ { "nested_infill_filament_id", 2 },
        { "nested_infill_density", filled ? "10%" : "0%" } }, Test::multifilament_config(2)));
    CHECK(print.object_extruders() == std::vector<unsigned int>{ 0, 1 });
    // At its floor, in the middle and at its ceiling.
    for (double height : { 10.5, 10.8, 0.5 * cube_size, 49.8 }) {
        CAPTURE(height);
        const auto [around, core] = filaments_around_and_in_core(print, height);
        CHECK(around == std::set<int>{ 0 });
        CHECK(core == std::set<int>{ 1 });
    }
}

TEST_CASE("The solid layers of a core count for the filaments of the object", "[NestedInfill]")
{
    // Without infill and shells around the core, nothing else needs the solid infill filament.
    const int core_filament = GENERATE(0, 2);
    CAPTURE(core_filament);
    Print print;
    Test::init_and_process_print({ Test::cube(cube_size) }, print, core_config({ { "sparse_infill_density", "0%" }, { "top_shell_layers", 0 }, { "bottom_shell_layers", 0 },
        { "nested_infill_density", "10%" }, { "internal_solid_filament_id", 3 }, { "nested_infill_filament_id", core_filament } },
        Test::multifilament_config(3)));
    CHECK(print.object_extruders() == std::vector<unsigned int>{ 0, core_filament == 0 ? 2u : 1u });
    CHECK(filaments_around_and_in_core(print, 10.5).second == (core_filament == 0 ? std::set<int>{ 0, 2 } : std::set<int>{ 1 }));
}

TEST_CASE("A core without a filament of its own needs no other one", "[NestedInfill]")
{
    Print print;
    Test::init_and_process_print({ Test::cube(cube_size) }, print, core_config({}, Test::multifilament_config(2)));
    CHECK(print.object_extruders() == std::vector<unsigned int>{ 0 });
    const auto [around, core] = filaments_around_and_in_core(print);
    CHECK(around == std::set<int>{ 0 });
    CHECK(core == std::set<int>{ 0 });
}

TEST_CASE("The filament of a core leaves the walls of the object as they are", "[NestedInfill]")
{
    Print same, other;
    Test::init_and_process_print({ Test::cube(cube_size) }, same, core_config({}, Test::multifilament_config(2)));
    Test::init_and_process_print({ Test::cube(cube_size) }, other, core_config({ { "nested_infill_filament_id", 2 } }, Test::multifilament_config(2)));
    const auto &same_layers  = same.objects().front()->layers();
    const auto &other_layers = other.objects().front()->layers();
    REQUIRE(same_layers.size() == other_layers.size());
    for (size_t i = 0; i < same_layers.size(); ++ i) {
        INFO("layer " << i);
        for (ExtrusionRole role : { erExternalPerimeter, erPerimeter })
            REQUIRE(extrusions(*same_layers[i]->regions().front(), role) == extrusions(*other_layers[i]->regions().front(), role));
    }
}

TEST_CASE("The filament of a core past the last one falls back to that of the object", "[NestedInfill]")
{
    Print print;
    Test::init_and_process_print({ Test::cube(cube_size) }, print, core_config({ { "nested_infill_filament_id", 5 } }, Test::multifilament_config(2)));
    CHECK(print.object_extruders() == std::vector<unsigned int>{ 0 });
}

TEST_CASE("Lightning infill of a core holds up its ceiling", "[NestedInfill]")
{
    // Alone and next to another lightning infill.
    const std::string pattern = GENERATE("rectilinear", "lightning");
    CAPTURE(pattern);
    Print print;
    slice_cube(print, { { "sparse_infill_pattern", pattern }, { "nested_infill_pattern", "lightning" },
                        { "nested_infill_density", "10%" } });
    // The ceiling is at 50 mm, with two solid layers below it.
    CHECK(length_between(layer_at(print, 48.9), erInternalInfill, 13., 60.) > 50.);
    CHECK(length_between(layer_at(print, 48.9), erInternalInfill, 13., 60.) > length_between(layer_at(print, 30.), erInternalInfill, 13., 60.));
}

TEST_CASE("Lightning infill around an empty core stays out of it", "[NestedInfill]")
{
    Print print;
    slice_cube(print, { { "sparse_infill_pattern", "lightning" } });
    for (const Layer *layer : print.objects().front()->layers())
        if (const LayerRegion *core = core_of(*layer); core != nullptr && ! core->slices.empty()) {
            INFO("z " << layer->print_z);
            REQUIRE(length_in(extrusions(*layer, erInternalInfill), offset_ex(to_expolygons(core->slices.surfaces), - scaled<float>(0.5))) == 0.);
        }
    // The top shell is 3 layers thick.
    CHECK(length_between(layer_at(print, cube_size - 1.2), erInternalInfill, 2., 60.) > 100.);
}

TEST_CASE("Locked zag infill of a core follows its walls", "[NestedInfill]")
{
    Print print;
    slice_cube(print, { { "nested_infill_pattern", "lockedzag" }, { "nested_infill_density", "10%" } });
    CHECK(length_between(layer_at(print, 0.5 * cube_size), erInternalInfill, 10.5, 12.) > 20.);
}

TEST_CASE("Interface shells add solid layers around a core to those inside it", "[NestedInfill]")
{
    const bool shells = GENERATE(false, true);
    CAPTURE(shells);
    Print print;
    slice_cube(print, { { "interface_shells", int(shells) }, { "nested_infill_density", "10%" } });
    double around = 0.;
    for (const Layer *layer : print.objects().front()->layers())
        if (layer->print_z > 3. && layer->print_z < cube_size - 3.)
            around += length_in_core_area(*layer) - solid_in(*core_of(*layer));
    CHECK((around > 1.) == shells);
}

TEST_CASE("The slope of a cone needs no solid infill in its core", "[NestedInfill]")
{
    Print print;
    TriangleMesh cone(its_make_cone(50., 80.));
    Test::init_and_process_print({ cone }, print, core_config({ { "nested_infill_density", "10%" },
                                                                { "ensure_vertical_shell_thickness", "ensure_all" } }));
    std::vector<const LayerRegion*> cores;
    for (const Layer *layer : print.objects().front()->layers())
        if (const LayerRegion *core = core_of(*layer); core != nullptr && ! core->slices.empty())
            cores.emplace_back(core);
    REQUIRE(cores.size() > 100);
    // Only its floor and its narrow end are solid.
    for (size_t i = 2; i + 2 < cores.size(); ++ i) {
        INFO("layer " << i << " of " << cores.size());
        REQUIRE(solid_in(*cores[i]) == 0.);
    }
    CHECK(solid_in(*cores.front()) > 0.);
}

TEST_CASE("A core slices along with settings that change the sparse infill", "[NestedInfill]")
{
    const auto [key, value] = GENERATE(table<std::string, std::string>({ { "infill_combination", "1" }, { "minimum_sparse_infill_area", "50" }, { "detect_narrow_internal_solid_infill", "1" } }));
    CAPTURE(key);
    Print print;
    slice_cube(print, { { key, value }, { "nested_infill_density", "10%" } });
    double inside = 0., around = 0.;
    for (const Layer *layer : print.objects().front()->layers())
        if (layer->print_z > 28. && layer->print_z < 32.) {
            inside += length_between(*layer, erInternalInfill, 13., 60.);
            around += length_between(*layer, erInternalInfill, 2., 8.);
        }
    CHECK(inside > 100.);
    CHECK(around > 100.);
}

TEST_CASE("The core keeps its depth from the parts without nested infill", "[NestedInfill]")
{
    // Two halves of a block, nested infill on for the left one. Its core keeps the depth from the right half too, as
    // from any surface, so that the right half is printed as it would be without nested infill.
    Model        model;
    ModelObject *object = model.add_object();
    object->add_instance();
    TriangleMesh left = make_cube(60., 60., 60.), right = make_cube(60., 60., 60.);
    right.translate(60.f, 0.f, 0.f);
    for (TriangleMesh *mesh : { &left, &right }) {
        ModelVolume *volume = object->add_volume(std::move(*mesh), ModelVolumeType::MODEL_PART, false);
        volume->config.set_key_value("nested_infill", new ConfigOptionBool(volume == object->volumes.front()));
    }
    // A modifier turning the core off in the lower part.
    TriangleMesh below = make_cube(60., 60., 30.);
    ModelVolume *modifier = object->add_volume(std::move(below), ModelVolumeType::PARAMETER_MODIFIER, false);
    modifier->config.set_key_value("nested_infill", new ConfigOptionBool(false));
    object->ensure_on_bed();

    Print              print;
    DynamicPrintConfig config = core_config({ { "nested_infill_density", "10%" } });
    config.set_deserialize_strict("nested_infill", "0");
    print.apply(model, config);
    print.process();

    // Nor within the depth above the modifier, which ends at 30 mm.
    CHECK(core_of(layer_at(print, 20.))->slices.empty());
    CHECK(core_of(layer_at(print, 38.))->slices.empty());
    const Layer       &layer = layer_at(print, 45.);
    const LayerRegion &core  = *core_of(layer);
    REQUIRE(core.slices.surfaces.size() == 1);
    // From 10 mm inside the left face to 10 mm before where the halves meet.
    const BoundingBox box = get_extents(core.slices.surfaces.front().expolygon);
    CHECK_THAT(unscaled<double>(box.size().y()), WithinAbs(40., 0.1));
    CHECK_THAT(unscaled<double>(box.min.x() - get_extents(layer.lslices).min.x()), WithinAbs(10., 0.1));
    CHECK_THAT(unscaled<double>(box.size().x()), WithinAbs(40., 0.1));
    // The right half keeps all of its area.
    double without = 0.;
    for (const LayerRegion *region : layer.regions())
        if (! region->region().is_core() && ! region->region().config().nested_infill.value)
            without += area(to_expolygons(region->slices.surfaces));
    CHECK_THAT(unscaled<double>(unscaled<double>(without)), WithinRel(3600., 0.01));
}

TEST_CASE("The walls of a core are printed before the infill", "[NestedInfill]")
{
    Print print;
    slice_cube(print, { { "nested_infill_density", "10%" } });
    GCodeProcessorResult result;
    Test::gcode(print, &result);
    const double z        = layer_at(print, 0.5 * cube_size).print_z;
    bool         infill   = false;
    size_t       walls    = 0;
    for (const GCodeProcessorResult::MoveVertex &move : result.moves)
        if (move.type == EMoveType::Extrude && std::abs(move.position.z() - z) < 0.01) {
            infill |= move.extrusion_role == erInternalInfill;
            if (move.extrusion_role == erPerimeter) {
                CHECK_FALSE(infill);
                ++ walls;
            }
        }
    // The inner wall of the object and that of the core.
    CHECK(walls >= 8);
    CHECK(infill);
}

TEST_CASE("The spiral vase mode has no core", "[NestedInfill]")
{
    Print print;
    slice_cube(print, { { "spiral_mode", 1 }, { "wall_loops", 1 }, { "top_shell_layers", 0 }, { "sparse_infill_density", "0%" } });
    for (const Layer *layer : print.objects().front()->layers())
        if (const LayerRegion *core = core_of(*layer); core != nullptr)
            REQUIRE(core->slices.empty());
}

TEST_CASE("Every separate body has a core of its own", "[NestedInfill]")
{
    // Two blocks, and one too small for a core.
    TriangleMesh bodies = make_cube(50., 50., 60.);
    TriangleMesh second = make_cube(40., 60., 60.);
    second.translate(60.f, 0.f, 0.f);
    TriangleMesh small = make_cube(15., 15., 60.);
    small.translate(110.f, 0.f, 0.f);
    bodies.merge(second);
    bodies.merge(small);
    Print print;
    Test::init_and_process_print({ bodies }, print, core_config({ { "nested_infill_density", "10%" } }));
    const Layer      &layer = layer_at(print, 30.);
    const ExPolygons  core  = to_expolygons(core_of(layer)->slices.surfaces);
    REQUIRE(layer.lslices.size() == 3);
    REQUIRE(core.size() == 2);
    const double total = unscaled<double>(unscaled<double>(area(core)));
    CHECK_THAT(total, WithinRel(30. * 30. + 20. * 40., 0.01));
}

TEST_CASE("The core of a frame runs through all of its bars", "[NestedInfill]")
{
    // The edges of a cube of 80 mm as bars 20 mm thick, a body with five holes through it.
    TriangleMesh frame;
    for (int i = 0; i < 4; ++ i) {
        const float a = i % 2 == 0 ? 0.f : 60.f, b = i / 2 == 0 ? 0.f : 60.f;
        TriangleMesh x = make_cube(80., 20., 20.), y = make_cube(20., 80., 20.), z = make_cube(20., 20., 80.);
        x.translate(0.f, a, b);
        y.translate(a, 0.f, b);
        z.translate(a, b, 0.f);
        for (const TriangleMesh *bar : { &x, &y, &z })
            frame.merge(*bar);
    }
    Print print;
    Test::init_and_process_print({ frame }, print, core_config({ { "nested_infill_depth", 3 }, { "nested_infill_density", "10%" } }));
    // A ring in the bars at the bottom, and a cavity in each of the four upright ones.
    const ExPolygons bottom = to_expolygons(core_of(layer_at(print, 4.))->slices.surfaces);
    REQUIRE(bottom.size() == 1);
    CHECK(bottom.front().holes.size() == 1);
    CHECK(core_of(layer_at(print, 40.))->slices.surfaces.size() == 4);
    for (const Layer *layer : print.objects().front()->layers())
        if (const LayerRegion *core = core_of(*layer); core != nullptr)
            REQUIRE(diff_ex(to_expolygons(core->slices.surfaces), offset_ex(layer->lslices, - scaled<float>(2.95), jtRound)).empty());
}

TEST_CASE("The core of a hollow body keeps its offset from the void", "[NestedInfill]")
{
    // The void is a mesh of its own inside the body, turned inside out.
    TriangleMesh body = make_cube(80., 80., 80.);
    TriangleMesh hole = make_cube(30., 30., 30.);
    hole.translate(25.f, 25.f, 25.f);
    hole.flip_triangles();
    body.merge(hole);
    Print print;
    Test::init_and_process_print({ body }, print, core_config({ { "nested_infill_depth", 5 }, { "nested_infill_density", "10%" } }));
    const ExPolygons middle = to_expolygons(core_of(layer_at(print, 40.))->slices.surfaces);
    REQUIRE(middle.size() == 1);
    REQUIRE(middle.front().holes.size() == 1);
    const BoundingBox around_void = get_extents(middle.front().holes.front());
    CHECK_THAT(unscaled<double>(around_void.size().x()), WithinAbs(40., 0.1));
    CHECK(core_of(layer_at(print, 15.))->slices.surfaces.front().expolygon.holes.empty());
}

TEST_CASE("The walls of a core never run into those of the object", "[NestedInfill]")
{
    // Offsets smaller than the walls, and more walls than anyone would want.
    const auto [core_depth, loops] = GENERATE(table<double, int>({ { 0., 2 }, { 0.01, 2 }, { 0.9, 2 }, { 1.234567, 3 }, { 10., 2 }, { 10., 30 }, { 3., 12 } }));
    CAPTURE(core_depth, loops);
    Print print;
    slice_cube(print, { { "nested_infill_depth", core_depth }, { "wall_loops", loops }, { "nested_infill_wall_loops", GENERATE(1, 3) } });
    size_t layers = 0;
    for (const Layer *layer : print.objects().front()->layers()) {
        const LayerRegion *core = core_of(*layer);
        if (core == nullptr || layer->id() % 10 != 0)
            continue;
        const Polylines core_walls = extrusions(*core, erPerimeter);
        if (core_walls.empty())
            continue;
        ++ layers;
        INFO("z " << layer->print_z);
        const ExPolygons object_walls = offset_ex(union_ex(offset(extrusions(*layer->regions().front(), erPerimeter), scaled<float>(0.2))), scaled<float>(0.2));
        REQUIRE(length_in(core_walls, object_walls) == 0.);
    }
    CHECK(layers > 5);
}

TEST_CASE("A small part has a core behind a thin offset", "[NestedInfill]")
{
    // A knob 20 mm wide. With an offset of 2.5 mm the core is 15 mm wide, with one of 12 mm there is none.
    const double offset = GENERATE(2.5, 12.);
    CAPTURE(offset);
    Print print;
    TriangleMesh knob = make_cylinder(10., 25.);
    Test::init_and_process_print({ knob }, print, core_config({ { "nested_infill_depth", offset } }));
    const Layer &middle = layer_at(print, 10.);
    const LayerRegion *core = core_of(middle);
    if (offset > 10.) {
        CHECK((core == nullptr || core->slices.empty()));
        CHECK(length_between(middle, erInternalInfill, 2., 10.) > 10.);
    } else {
        REQUIRE(core != nullptr);
        REQUIRE(core->slices.surfaces.size() == 1);
        const BoundingBox box = get_extents(core->slices.surfaces.front().expolygon);
        CHECK_THAT(unscaled<double>(box.size().x()), WithinAbs(15., 0.15));
        CHECK(length_between(middle, erInternalInfill, 4., 10.) == 0.);
    }
}
