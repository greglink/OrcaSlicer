#pragma once

#include "libslic3r/ExPolygon.hpp"

#include <functional>
#include <vector>

// Geometry of the inner core of nested infill: the volume of an object deeper than the core offset from every surface.
// Works on the outlines of the layers and on numbers only, it knows nothing about a Print.
namespace Slic3r {

// One layer of the object, from the bottom of the object up.
struct InnerCoreLayer
{
    const ExPolygons *slices { nullptr };
    // Unscaled heights of the bottom and the top of the layer.
    double            bottom_z { 0. };
    double            print_z { 0. };
};

// Lengths are unscaled.
struct InnerCoreParams
{
    double offset { 10. };
    // Narrower parts of the core are left out.
    double min_width { 0. };
    // Radius of a ball rolled around the inside of the core, which rounds its edges and corners. 0 follows the surface.
    double membrane_radius { 0. };

    bool operator==(const InnerCoreParams &rhs) const
    {
        return offset == rhs.offset && min_width == rhs.min_width && membrane_radius == rhs.membrane_radius;
    }
};

// The area of the core on every layer.
std::vector<ExPolygons> inner_core_cavities(const std::vector<InnerCoreLayer> &layers, const InnerCoreParams &params,
                                            const std::function<void()> &throw_on_cancel = []() {});

} // namespace Slic3r
