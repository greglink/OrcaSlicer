# Nested infill — High Level Design

## Purpose and scope

Nested infill prints a second infill deep inside a part. Up to
`nested_infill_depth` from every surface the part is printed as usual, with its own
walls, shells and sparse infill. The volume deeper than that, the *core*, gets walls
and solid layers of its own and its own infill density, pattern and filament, usually sparser, so that a large object needs less
filament and time while keeping its strength near the surface, where loads are
carried. The core can also print with another filament, such as a cheap one from a
large spool.

The option is off by default. With it off no region, surface or path changes.
Spiral vase mode has no core, and neither does a height range printed as a
spiral vase.

| Key | UI label | Meaning |
| --- | --- | --- |
| `nested_infill` | Nested infill | Enables the core |
| `nested_infill_depth` | Nested infill depth | Distance from every surface to the core, in millimeters |
| `nested_infill_rounding` | Nested infill rounding | Radius that rounds the edges and corners of the core. 0 keeps the core at the same depth everywhere |
| `nested_infill_wall_loops` | Nested infill walls | Walls around the core, at least one |
| `nested_infill_solid_layers` | Nested infill solid layers | Solid layers at the floor and the ceiling of the core, at least one |
| `nested_infill_density`, `nested_infill_pattern` | Nested infill density, pattern | Infill of the core. 0% leaves it empty, with a warning |
| `nested_infill_filament_id` | Nested infill (Filament for Features) | Filament of the core. 0 is *Default*, as for every other feature: here, the filaments of the region around it |

All are region keys: they can be set on the process, an object, a part, a
modifier or a height range. On the Strength page they have a group of their own, after
Infill, so that the core's infill is set apart from the infill of the rest of the part.

*Cavity* is one connected area of the core on a layer. The *parent* is the region a
core was taken from.

## Core regions

The core is printed by a `PrintRegion` of its own, as fuzzy skin painting is.
For every volume region, painted region and fuzzy skin region with `nested_infill`
on, `generate_print_object_regions()` creates a core region with the config
`core_region_config()` derives from the parent: the core's density,
pattern and filament take the place of the sparse infill density, the sparse
infill pattern, and the filaments of the sparse infill, the inner walls and the
internal solid infill. Everything else, line widths and speeds included, is the
parent's. The infill and G-code stages treat the core as any other region.

The core is a region and not an object of its own because a layer is printed as a
whole: the object's walls are generated across the core, and the order of the
filaments, the infill around the core and the travel between them are planned once
for both.

A core region may have the same config as its parent, so the config cannot tell
them apart. `PrintRegion::core_parent_wall_filament()` does: it is the
filament of the parent's inner walls, and 0 for other regions. It is part of the
identity of a region. Parents with equal derived configs and equal wall filaments
share a core region.

`verify_update_print_object_regions()` derives the configs again when settings
change. A change that only affects the infill updates the region, and one that
changes which regions have a core slices the object again.

## Shape of the core

The code in `Feature/NestedInfill/` works on the outlines of the object's layers alone and
knows nothing about regions. `compute_core_cavities()` takes the outlines of all
layers and returns the core on each.

### The offset

A point is in the core when no void is closer to it than the offset, in any direction.
For a layer, the voids at a height *g* above or below have to be `sqrt(offset² - g²)`
away sideways. The layers are grouped into rings by that distance, rounded up, and the
core is the intersection of the outlines shared by the layers of each ring, shrunk by the
distance of the ring. Outlines shared by runs of 2ⁿ layers are computed once, so a ring
costs one intersection. The offset is at least the thickness of the top and the bottom
shell, and that of the walls plus one line of infill, so the core never reaches into them.
Parts too narrow for the core's walls and two lines of infill are left out.

### Rounding

With a rounding radius *r*, the core is what a ball of radius *r* can reach while it stays
inside the core of the offset alone: the volume at `offset + r` from every surface, grown by
*r* in 3D. Growing a layer takes the layers within *r* above and below it, each grown
sideways by `sqrt(r² - g²)` for its height *g* from the layer. The result is clipped by the
core of the offset alone, so the offset holds on every layer. A radius of 0 skips all of it.

Rounded core walls have no sharp folds at the corners of the object, where sharp ones would
concentrate the loads carried by the infill around the core, and more of that infill stays near
the corners.

### Ceilings

The ceilings of the core rest on the infill inside it. Below them, the core's solid layers
close it off before the infill around it continues above.

## Segmentation

`PrintObject::apply_core_segmentation()` runs in `slice()` once the
outlines of the layers are final, after elephant foot and hole compensation. It
computes the cavities once for each distinct set of shape settings, moves the
part of them inside the parents' slices to the core region, and stores them in
`LayerRegion::core_cavities`.

The offset is measured from the surfaces of the parts with nested infill: the outline
of each layer is the union of the slices of the regions with `nested_infill` on. That is
the outside of the object, and also where those regions meet regions without it, such as
another part, a modifier or a height range that turns it off. A part without nested
infill is then printed as it would be without the feature, and nothing it prints stands
over the core: in a rigid part with nested infill inside a flexible shell without it, the
core keeps the depth from the shell. Where every region of a layer has nested infill,
the outline is the layer's own (`Layer::lslices`). Regions with nested infill and different
settings share the outline, so no wall or offset appears where they meet; each takes the
part of its own cavities inside its slices. A piece of a cavity cut off by a parent's
border is dropped when it is too narrow.

Everything that shapes the core slices the object again: the core's settings
other than its pattern, and, when the object has a core, the wall count, the shell
thicknesses, and the line widths and filaments that set the spacing of the core's walls.

## Walls

`Layer::make_perimeters()` generates the walls of the object over the merged
slices of compatible regions, the core included, so they are what they would be
without it. The core never supplies the settings of that group and does not
receive its walls. `Layer::is_perimeter_compatible()` compares the filament of
the parent's inner walls for a core, since the core's own filament has no part in
these walls.

`LayerRegion::make_core_walls()` then draws the walls of each cavity, as
loops with the inner wall role. They are moved outwards by the infill/wall
overlap, so that the infill around the core, which ends at the outline of the
cavity, joins them the way infill joins the walls of the object. The infill of
the core joins their inside in the same way.

At least one wall is always there, and a 0 in a project file counts as one. It is what the
infill on both sides holds on to, and it closes the core where its outline slopes.

## Solid layers

The lowest `nested_infill_solid_layers` layers above a floor of the core are solid, and
the uppermost as many below a ceiling. Without them the infill of the core would
start on, and end below, the gaps between the lines of the infill around it. They are part
of the core and print with its filament. A floor that rests on sparse infill is bridged as
any other internal solid infill.

Where the core follows a sloping surface, or is rounded, it steps back a little on every
layer, and its walls cover that step, so no solid infill is added.
`PrintObject::discover_core_solid_layers()` compares each step with the width of the walls
and fills only the wider ones.

The ceiling of the core rests on the infill inside it. With a density of 0% it has to
bridge the whole core, which `Print::validate()` warns about.

## Infill

Most patterns need nothing: they fill the core's surfaces with the core region's
config. Lightning is laid out for the object as a whole:
`PrintObject::prepare_lightning_infill_data()` grows the trees of the ordinary
regions from their own outlines, which end at the core. Core regions with lightning
infill get trees of their own, shared by core regions with the same settings.
`FillLightning::RegionGenerators` holds them by region, as `RegionOctrees` does for
the octrees. Adaptive cubic and support cubic in the core use the octrees of the
object, as any region does.

Fills of regions with equal parameters are merged into one. A core with lightning is
kept apart by `SurfaceFillParams::core_region`, as it would otherwise be filled
from the parent's trees.

## Filament

`nested_infill_filament_id` follows the rules in
[filament-for-features.md](filament-for-features.md). It selects the filament of
the core's walls, solid layers and infill. 0 is never seen past `core_region_config()`,
which resolves it to the filaments of the parent.

Temperatures, cooling, flow ratio and the limit of the volumetric flow belong to the
filament, so the core gets those of its own one. Line widths and speeds belong to the
process and are those of the parent. A filament that needs a different line width or speed
therefore needs a compromise between both, so filaments of the same kind work best.

A layer is printed filament by filament. With a core filament of its own, the
infill around the core may be printed before the core's walls, which are then
laid over the ends of its lines, as when infill is printed first. With one
filament, the core's walls are printed with the inner walls, before the infill.

## Other settings

- `interface_shells` makes the surfaces between regions solid. With it on, there are
  solid layers around the core in addition to those inside it.
- `ensure_vertical_shell_thickness` adds nothing to the core.
- Infill combination applies to the core as to any region.
- `minimum_sparse_infill_area` does not apply to the core. It would fill the narrow
  end of a core with solid infill, where nothing needs it.
- The core's walls print at the inner wall speed, also where the core slopes. Overhang
  slowdown applies to the walls generated for the object only. With a rounding radius
  the slopes stay within the radius, and with 0 they follow the surface of the object.
