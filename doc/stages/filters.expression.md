(filters.expression)=

# filters.expression

The **Expression Filter** applies filtering to the input point cloud
based on a set of criteria on the given dimensions.

```{eval-rst}
.. embed::
```

```{eval-rst}
.. streamable::
```

## Example

This example passes through all points whose `Z` value is in the
range \[0,100\]
and whose `Classification` equals 2 (corresponding to ground in LAS).

```json
[
    "input.las",
    {
        "type":"filters.expression",
        "expression":"(Z >= 0 && Z <= 100) && Classification == 2"
    },
    {
        "type":"writers.las",
        "filename":"filtered.las"
    }
]
```

The equivalent pipeline invoked via the PDAL `translate` command would be

```bash
$ pdal translate -i input.las -o filtered.las -f range --filters.expression.expression="(Z >= 0 && Z <= 100) && Classification == 2"
```

Expressions may also use math functions such as `abs()`. This example passes
through only the points whose `Z` value is within 2.5 units of 1500 and whose
distance from `X = 637000` is less than 100:

```json
[
    "input.las",
    {
        "type":"filters.expression",
        "expression":"abs(Z - 1500) <= 2.5 && abs(X - 637000) < 100"
    },
    "filtered.las"
]
```

See {ref}`Expression Syntax <pdal_expression>` for the full list of supported
operators and functions.

## Options

expression

: An {ref}`expression <pdal_expression>` that limits points passed to a filter.
