---
orphan: true
---

(pdal_expression)=

# Expression Syntax

The PDAL expression syntax is a subset of that found in a great many programming languages.
Specifically, it uses a limited set of operators from the C language. Dimension names
can be used where a variable or constant would be used. Double-precision constants are
supported.

All mathematical operations are done with double-precision floating point. There is no
automatic conversion of numeric values to logical values.  For example, the following is
not permitted:

```
((Intensity > 0) && Classification)
```

Instead, you must write:

```
((Intensity > 0) && (Classification != 0))
```

## Mathematical Operators

```{eval-rst}
.. list-table::
    :widths: 10 30 30
    :header-rows: 1

    * - Operator
      - Function
      - Example
    * - `*`
      - Multiplication
      - Intensity * 64.0
    * - /
      - Division
      - Green / 255
    * - `+`
      - Addition
      - Classification + 255
    * - `-`
      - Subtraction
      - X \- 64215.2
```

## Logical Operators

```{eval-rst}
.. list-table::
    :widths: 10 30 30
    :header-rows: 1

    * - Operator
      - Function
      - Example
    * - !
      - Not
      - !(X < 25)
    * - `>`
      - Greater
      - X > 52.523
    * - >=
      - Greater Than or Equal
      - X >= 52.523
    * - `<`
      - Less
      - Y < -28.456
    * - <=
      - Less Than or Equal
      - X <= 0
    * - ==
      - Equal
      - Classification == 7
    * - !=
      - Not Equal
      - Classification != 7
    * - &&
      - And
      - Classification == 7 && Intensity > 64
    * - ||
      - Or
      - Classification == 7 || Classification == 8
```

The order or operations is as listed, which matches that of the C language. Parentheses are
supported to alter the order of operations.

## Functions

Functions may be used anywhere a value can appear, in both conditional expressions
(such as {ref}`filters.expression`) and assignment expressions (such as
{ref}`filters.assign`). Function names are lower case and their arguments may be
any value expression, including dimension names and other function calls.

### Math Functions

Each of these functions takes a single value argument and returns a value.

```{eval-rst}
.. list-table::
    :widths: 15 35 30
    :header-rows: 1

    * - Function
      - Description
      - Example
    * - abs, fabs
      - Absolute value
      - abs(Z - 1500) < 10
    * - floor
      - Largest integer value not greater than the argument
      - floor(X)
    * - ceil
      - Smallest integer value not less than the argument
      - ceil(GpsTime)
    * - round
      - Nearest integer value, rounding halfway cases away from zero
      - round(Intensity / 256)
    * - sqrt
      - Square root
      - sqrt(X * X + Y * Y)
    * - sin, cos, tan
      - Trigonometric functions (argument in radians)
      - cos(ScanAngleRank * 3.14159 / 180)
    * - asin, acos, atan
      - Inverse trigonometric functions (result in radians)
      - atan(Y / X)
    * - sinh, cosh, tanh
      - Hyperbolic functions
      - tanh(Z)
    * - asinh, acosh
      - Inverse hyperbolic functions
      - asinh(Z)
    * - log, log2, log10
      - Natural, base-2 and base-10 logarithms
      - log10(Intensity)
    * - exp, exp2
      - e and 2 raised to the given power
      - exp2(ReturnNumber)
```

### Constant Functions

These functions take no arguments and return a constant value.

```{eval-rst}
.. list-table::
    :widths: 15 35 30
    :header-rows: 1

    * - Function
      - Description
      - Example
    * - nan()
      - Not-a-number
      - Z = nan()
    * - lowest()
      - Lowest representable double-precision value
      - Z = lowest()
    * - highest()
      - Highest representable double-precision value
      - Z = highest()
```

### Logical Functions

These functions take a single value argument and return a logical value. They can
only be used in conditional expressions.

```{eval-rst}
.. list-table::
    :widths: 15 35 30
    :header-rows: 1

    * - Function
      - Description
      - Example
    * - isnan
      - True if the argument is not-a-number
      - !isnan(GpsTime)
    * - ismax
      - True if the argument is the value returned by highest()
      - ismax(Z)
    * - ismin
      - True if the argument is the value returned by lowest()
      - ismin(Z)
```

## Examples

```
((Classification == 7 || Classification == 8) && NumberOfReturns == 1)
```

Selects points with a classification of 7 or 8 and number of returns equal to 1.  Note
that in this case the parentheses are necessary.

```
X > 2500 && X < 4700 && Y > 0
```

Selects points with an X between 2500 and 4700 and a positive Y value.

```
(NumberOfReturns > 1 && ReturnNumber == 1)
```

Selects "first" returns from a laser pulse.

```
!(NumberOfReturns == 1)
```

Selects only those points where the laser pulse generated multiple returns.

```
abs(Z - 1500) <= 2.5
```

Selects points whose Z value is within 2.5 units of 1500.
