---
jupytext:
  formats: md:myst
  text_representation:
    extension: .md
    format_name: myst
kernelspec:
  display_name: Python 3
  language: python
  name: python3
---

(filters.smrf)=

# filters.smrf

The **Simple Morphological Filter (SMRF)** classifies ground points based
on the approach outlined in {cite:p}`pingel2013improved`.

The filter grids the minimum Z value of the selected returns, runs a
progressive morphological opening over that surface to flag object cells,
fills the gaps to form a provisional DEM, and then labels each point as ground
if it lies within `threshold + scalar * slope` of that DEM.

## Differences from the paper

PDAL follows the four stages of the published algorithm, with a few
simplifications. These affect results, so outputs will not exactly reproduce
the numbers reported in the paper.

- **Structuring element.** The paper uses a disk. PDAL uses a diamond
  (repeated 4-neighbour erosion and dilation), which removes slightly less for
  a given `window`, especially for diagonally oriented features.
- **Filling empty cells.** The paper fills gaps with spring-metaphor
  inpainting. PDAL fills each empty cell with the average of the 8 nearest
  non-empty cells, which the paper reports as performing nearly as well.
- **Elevation and slope at each point.** The paper interpolates the
  provisional DEM and its slope at each point (cubic spline). PDAL uses the
  value of the cell that contains the point.
- **Default `window`.** The paper's 18 m was paired with a 1 m cell. PDAL
  defaults to `18 * cell`, so the window stays 18 cells whatever the map units
  are. Set `window` explicitly if you change `cell` and want a fixed distance.
- **Returns.** The paper recommends using first and last returns. PDAL
  defaults to `returns` of "last, only". Points that are not processed keep
  their existing classification.

```{eval-rst}
.. embed::
```

## Example #1

The sample pipeline below uses the SMRF filter to segment ground and non-ground
returns, using default options, and writing only the ground returns to the
output file.

```{code-cell}
:tags: [remove-cell]

import os
import sys

conda_env_path = os.environ.get('CONDA_PREFIX', sys.prefix)
proj_data = os.path.join(os.path.join(conda_env_path, 'share'), 'proj')
os.environ["PROJ_DATA"] = proj_data
```

```{code-cell}
json = """
[
    {
        "bounds": "([-10425171.940, -10423171.940], [5164494.710, 5166494.710])",
        "filename": "https://s3-us-west-2.amazonaws.com/usgs-lidar-public/IA_FullState/ept.json",
        "type": "readers.ept"
    },
    {
        "type":"filters.smrf"
    },
    {
        "type":"filters.expression",
        "expression":"Classification == 2"
    },
    "output.laz"
]
"""

import pdal
pipeline = pdal.Pipeline(json)
count = pipeline.execute()
print(f"Output contains {count} points")
```

## Example #2

A more complete example, specifying some options. These match the
optimized parameters for Sample 1 given in Table 3 of {cite:p}`pingel2013improved`.

```{code-cell}
json = """
[
    {
        "bounds": "([-10425171.940, -10423171.940], [5164494.710, 5166494.710])",
        "filename": "https://s3-us-west-2.amazonaws.com/usgs-lidar-public/IA_FullState/ept.json",
        "type": "readers.ept"
    },
    {
        "type":"filters.smrf",
        "scalar":1.2,
        "slope":0.2,
        "threshold":0.45,
        "window":16.0
    },
    {
        "type":"filters.expression",
        "expression":"Classification == 2"
    },
    "output.laz"
]
"""

import pdal
pipeline = pdal.Pipeline(json)
count = pipeline.execute()
print(f"Output contains {count} points")
```

## Options

cell

: Cell size. \[Default: 1.0\]

classbits

: Selectively ignore points marked as "synthetic", "keypoint", or "withheld".
  \[Default: empty string, use all points\]

cut

: Spacing of the cut net, in map units. Useful for removing very large
  buildings in rugged terrain. Cells along a grid of lines spaced `cut` apart
  are replaced with a morphological opening of radius `2 * ceil(cut / cell)`
  cells, and those cells are always interpolated in the provisional DEM. This
  follows Pingel's reference implementation. (`cut=0` skips the net cutting
  step.) \[Default: 0.0\]

dir

: Optional output directory for debugging intermediate rasters.

ignore

: A {ref}`range <ranges>` of values of a dimension to ignore.

returns

: Return types to include in output.  Valid values are "first", "last",
  "intermediate" and "only". \[Default: "last, only"\]

scalar

: Elevation scaling factor, applied to the slope (rise over run) of the
  provisional DEM. A point is ground if its vertical distance to the DEM is at
  most `threshold + scalar * slope`. \[Default: **1.25**\]

slope

: Slope tolerance (rise over run) for the progressive filter. At a window
  radius of `r` cells, a cell is flagged as an object if the opening lowers it
  by more than `slope * r * cell`. \[Default: **0.15**\]

threshold

: Elevation threshold, in map units. See `scalar`. \[Default: **0.5**\]

window

: Maximum window radius, in map units. The progressive filter grows the
  window one cell at a time up to `ceil(window / cell)` cells.
  \[Default: **18 \* cell**\]

```{include} ground_cls_opts.md
```

```{include} filter_opts.md
```
