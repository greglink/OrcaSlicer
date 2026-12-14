#include "InnerCore.hpp"

#include "libslic3r/ClipperUtils.hpp"
#include "libslic3r/ExPolygon.hpp"
#include "libslic3r/Point.hpp"
#include "libslic3r/libslic3r.h"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <functional>
#include <utility>
#include <vector>

#include <oneapi/tbb/blocked_range.h>
#include <oneapi/tbb/parallel_for.h>

namespace Slic3r {
namespace {

// Tolerance of the outlines, far below the width of an extrusion.
constexpr double CORE_RESOLUTION = 0.01;

ExPolygons grow_round(const ExPolygons &area, double delta) { return offset_ex(area, scaled<float>(delta), jtRound, scaled<double>(CORE_RESOLUTION)); }

// The volume deeper than the offset from every surface, layer by layer.
std::vector<ExPolygons> offset_volume(const std::vector<InnerCoreLayer> &layers, double depth, double min_width, const std::function<void()> &throw_on_cancel)
{
    const int count = int(layers.size());
    std::vector<ExPolygons> out(layers.size());

    // Outlines shared by runs of 2^level layers starting at each layer, to intersect any range of layers at once.
    std::vector<std::vector<ExPolygons>> runs(1);
    runs.front().resize(count);
    tbb::parallel_for(tbb::blocked_range<int>(0, count), [&](const tbb::blocked_range<int> &range) {
        for (int i = range.begin(); i < range.end(); ++ i)
            runs.front()[i] = expolygons_simplify(*layers[i].slices, scaled<double>(CORE_RESOLUTION));
    });
    // Gaps between the top or the bottom of a layer and the layers above and below it.
    const auto gap = [&layers](int from, int to) { return to > from ? layers[to].bottom_z - layers[from].print_z : layers[from].bottom_z - layers[to].print_z; };
    int widest = 1;
    for (int i = 0, j = 0; i < count; ++ i) {
        while (j < i && gap(j, i) >= depth)
            ++ j;
        widest = std::max(widest, 2 * (i - j) + 1);
    }
    for (int length = 2; length <= std::min(widest, count); length *= 2) {
        const std::vector<ExPolygons> &half = runs.back();
        std::vector<ExPolygons>        run(count);
        tbb::parallel_for(tbb::blocked_range<int>(0, count - length + 1), [&](const tbb::blocked_range<int> &range) {
            for (int i = range.begin(); i < range.end(); ++ i) {
                throw_on_cancel();
                run[i] = intersection_ex(half[i], half[i + length / 2]);
            }
        });
        runs.emplace_back(std::move(run));
    }
    const auto shared_by = [&runs](int first, int last) {
        size_t level = 0;
        while ((size_t(2) << level) <= size_t(last - first + 1))
            ++ level;
        const ExPolygons &head = runs[level][first];
        const ExPolygons &tail = runs[level][last + 1 - (1 << level)];
        return &head == &tail ? head : intersection_ex(head, tail);
    };

    // A void at a height g above or below a layer has to be sqrt(depth^2 - g^2) away from the core sideways. Group the layers
    // into rings by that distance, rounded up, so that the core is never closer to a surface than the offset.
    constexpr double max_ring_step = 0.25;
    constexpr int    max_rings     = 40;
    const int    rings     = std::clamp(int(std::ceil(depth / max_ring_step)), 1, max_rings);
    const double ring_step = depth / rings;
    const double bottom    = layers.front().bottom_z;
    const double top       = layers.back().print_z;
    tbb::parallel_for(tbb::blocked_range<int>(0, count, 1), [&](const tbb::blocked_range<int> &range) {
        for (int i = range.begin(); i < range.end(); ++ i) {
            throw_on_cancel();
            if (layers[i].bottom_z - bottom < depth - EPSILON || top - layers[i].print_z < depth - EPSILON)
                continue;
            ExPolygons core;
            int        first = i, last = i;
            double     area  = -1.;
            for (int ring = 0; ring < rings; ++ ring) {
                const double radius = depth - ring * ring_step;
                const double reach  = ring + 1 == rings ? depth : std::sqrt(std::max(0., sqr(depth) - sqr(radius - ring_step)));
                while (first > 0 && gap(i, first - 1) < reach - EPSILON)
                    -- first;
                while (last + 1 < count && gap(i, last + 1) < reach - EPSILON)
                    ++ last;
                ExPolygons shared = shared_by(first, last);
                // The same outline at a smaller distance adds nothing.
                const double shared_area = Slic3r::area(shared);
                if (ring > 0 && std::abs(shared_area - area) <= 1e-9 * area)
                    continue;
                area = shared_area;
                // Keeping the distance to every point of the outline, so round around the corners pointing inside.
                ExPolygons inside = grow_round(shared, - radius);
                core = ring == 0 ? std::move(inside) : intersection_ex(core, inside);
                if (core.empty())
                    break;
            }
            if (! core.empty() && min_width > 0.)
                // The corners of an opening may stick out.
                core = intersection_ex(core, opening_ex(core, scaled<float>(0.5 * min_width)));
            out[i] = expolygons_simplify(core, scaled<double>(CORE_RESOLUTION));
        }
    });
    return out;
}

// Rolls a ball of the given radius around the inside of the core: shrinks the core by the radius in 3D, then grows it back.
// What a ball of that radius cannot reach is left out, so that the edges and the corners of the core are rounded.
std::vector<ExPolygons> round_volume(const std::vector<InnerCoreLayer> &layers, const std::vector<ExPolygons> &centers, double radius,
                                     const std::function<void()> &throw_on_cancel)
{
    const int count = int(layers.size());
    std::vector<ExPolygons> out(layers.size());
    // Heights between the middles of two layers, as the ball is centered on one layer and reaches the others.
    const auto mid = [&layers](int i) { return 0.5 * (layers[i].bottom_z + layers[i].print_z); };
    tbb::parallel_for(tbb::blocked_range<int>(0, count, 1), [&](const tbb::blocked_range<int> &range) {
        for (int i = range.begin(); i < range.end(); ++ i) {
            throw_on_cancel();
            ExPolygons grown;
            for (int j = i; j >= 0 && std::abs(mid(i) - mid(j)) < radius; -- j)
                if (! centers[j].empty())
                    append(grown, grow_round(centers[j], std::sqrt(sqr(radius) - sqr(mid(i) - mid(j)))));
            for (int j = i + 1; j < count && std::abs(mid(i) - mid(j)) < radius; ++ j)
                if (! centers[j].empty())
                    append(grown, grow_round(centers[j], std::sqrt(sqr(radius) - sqr(mid(i) - mid(j)))));
            out[i] = expolygons_simplify(union_ex(grown), scaled<double>(CORE_RESOLUTION));
        }
    });
    return out;
}

} // namespace

std::vector<ExPolygons> inner_core_cavities(const std::vector<InnerCoreLayer> &layers, const InnerCoreParams &params, const std::function<void()> &throw_on_cancel)
{
    if (layers.empty())
        return {};
    if (params.membrane_radius <= 0.)
        return offset_volume(layers, params.offset, params.min_width, throw_on_cancel);
    // The centers of the ball are as far from every surface as the offset and the radius together. The ball is placed by the
    // middles of the layers, so the result is clipped by the offset volume to keep the offset within each layer too.
    const std::vector<ExPolygons> centers = offset_volume(layers, params.offset + params.membrane_radius, 0., throw_on_cancel);
    const std::vector<ExPolygons> bound   = offset_volume(layers, params.offset, params.min_width, throw_on_cancel);
    std::vector<ExPolygons>       core    = round_volume(layers, centers, params.membrane_radius, throw_on_cancel);
    tbb::parallel_for(tbb::blocked_range<size_t>(0, core.size()), [&](const tbb::blocked_range<size_t> &range) {
        for (size_t i = range.begin(); i < range.end(); ++ i) {
            if (core[i].empty())
                continue;
            core[i] = intersection_ex(core[i], bound[i]);
            if (params.min_width > 0.)
                core[i] = intersection_ex(core[i], opening_ex(core[i], scaled<float>(0.5 * params.min_width)));
        }
    });
    return core;
}

} // namespace Slic3r
