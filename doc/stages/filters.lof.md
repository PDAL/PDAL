(filters.lof)=

# filters.lof

The **Local Outlier Factor (LOF) filter** was introduced as a method
of determining the degree to which an object is an outlier. This filter
is an implementation of the method
described in {cite:p}`breunig2000lof`.

The filter creates three new dimensions, `NNDistance`,
`LocalReachabilityDistance` and `LocalOutlierFactor`, all of which are
double-precision floating values. The neighborhood of a point is its k nearest
neighbors, not counting the point itself (the number of k neighbors is set
with the [minpts] option). The `NNDistance` dimension records the Euclidean
distance between a point and its k-th nearest neighbor. The
`LocalReachabilityDistance` is the local reachability density: the inverse of
the mean of all reachability distances for the neighborhood. This reachability
distance is defined as the max of the Euclidean distance to a neighboring point
and that neighbor's own previously computed `NNDistance`. Finally, each point
has a `LocalOutlierFactor`, which is the mean, over the neighborhood, of the
ratio of each neighbor's `LocalReachabilityDistance` to the point's own.
Values near 1 indicate a point with about the same density as its neighbors,
and values well above 1 indicate an outlier.

Every non-empty point view must contain more than [minpts] points, and every
point must have at least [minpts] neighbors. A point with a NaN coordinate has
no neighbors, so it causes an error.

In practice, setting the [minpts] parameter appropriately and subsequently
filtering outliers based on the computed `LocalOutlierFactor` can be
difficult. The authors present some work on establishing upper and lower bounds
on LOF values, and provide some guidelines on selecting [minpts] values, which
users of this filter should find instructive.

```{note}
To inspect the newly created, non-standard dimensions, be sure to write to an
output format that can support arbitrary dimensions, such as BPF.
```

```{note}
In earlier PDAL releases (up to v2.2.0), `NNDistance` was stored in the
`KDistance` Dimemsion.
```

```{note}
In PDAL 2.10 and earlier, each point was counted as one of its own neighbors
when computing `LocalReachabilityDistance` and `LocalOutlierFactor`, which does
not match the paper. `NNDistance` is unchanged, but the other two values differ
from earlier releases, so thresholds on `LocalOutlierFactor` may need to be
revisited.
```

```{eval-rst}
.. embed::
```

## Example

The sample pipeline below computes the LOF with a neighborhood of 20 neighbors,
followed by an expression filter that keeps only points whose
`LocalOutlierFactor` is below 1.2, removing likely outliers before writing the
output.

```json
[
    "input.las",
    {
        "type":"filters.lof",
        "minpts":20
    },
    {
        "type":"filters.expression",
        "expression":"LocalOutlierFactor < 1.2"
    },
    "output.laz"
]
```

## Options

minpts

: The number of k nearest neighbors, not counting the point itself. Must be
  at least 1 and less than the number of points in each non-empty view.
  \[Default: 10\]

```{include} filter_opts.md
```
