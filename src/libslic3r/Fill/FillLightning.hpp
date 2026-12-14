#ifndef slic3r_FillLightning_hpp_
#define slic3r_FillLightning_hpp_

#include "libslic3r/ExPolygon.hpp"
#include "FillBase.hpp"
#include <cstddef>
#include <memory>
#include <functional>
#include <utility>
#include <vector>
#include "libslic3r/Polyline.hpp"

namespace Slic3r { class Point; }

namespace Slic3r {

class PrintObject;
class PrintRegion;

namespace FillLightning {

class Generator;
// To keep the definition of Octree opaque, we have to define a custom deleter.
struct GeneratorDeleter { void operator()(Generator *p); };
using  GeneratorPtr = std::unique_ptr<Generator, GeneratorDeleter>;

// With `inner_core`, the generator fills the inner core printed by that region. Otherwise it fills the object except for its inner cores.
GeneratorPtr build_generator(const PrintObject &print_object, const std::function<void()> &throw_on_cancel_callback, const PrintRegion *inner_core = nullptr);

// Orca: The generators of an object, as the trees in an inner core have to end at its walls.
struct RegionGenerators
{
    GeneratorPtr              object;
    // By region, empty for a region that is no inner core with lightning infill.
    std::vector<GeneratorPtr> inner_cores;

    Generator *region(size_t region_id) const
    {
        return region_id < inner_cores.size() && inner_cores[region_id] ? inner_cores[region_id].get() : object.get();
    }
};

class Filler : public Slic3r::Fill
{
public:
    ~Filler() override = default;
    bool is_self_crossing() override { return false; }

    Generator   *generator { nullptr };
protected:
    Fill* clone() const override { return new Filler(*this); }

    void _fill_surface_single(const FillParams              &params,
                              unsigned int                   thickness_layers,
                              const std::pair<float, Point> &direction,
                              ExPolygon                      expolygon,
                              Polylines &polylines_out) override;

    // Let the G-code export reoder the infill lines.
	bool no_sort() const override { return false; }
};

} // namespace FillAdaptive
} // namespace Slic3r

#endif // slic3r_FillLightning_hpp_
