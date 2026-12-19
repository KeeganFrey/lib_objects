# lib_objects — Math

`lobj_math.h` is the small 3D math library that shapes, transforms and mass
properties are built on (design note §2, §5). This page explains the
conventions and the reasoning behind the less obvious behaviour. Shapes,
mass properties, materials and OBJ loading have their own page,
[shapes.md](shapes.md).

<!-- lobj_math.h below is plain text on purpose: Doxygen links it to the
     header's page, while a relative Markdown link breaks in the HTML. -->

**The header is the reference.** Every function is documented in
lobj_math.h (in `include/lib_objects/`); this page does not repeat that
list. To browse it as HTML, build the `lobj_docs` target (needs Doxygen):

```sh
cmake --build build --target lobj_docs   # output: build/docs/html/index.html
```

---

## 1. Using it

```c
#include "lib_objects/lobj_math.h"
```

The library is **header-only**: every function is `static inline`, takes no
`lobj_ctx` and has no side effects (design note §4.4 rule 1). There is nothing
to initialize. Linking `lib_objects` through CMake adds `libm` where a
platform needs it.

The header also compiles as C++11 or later, checked by
`tests/test_math_cpp.cpp`. C uses `_Generic` to pick the `<math.h>` function
for `real`; C++ uses the `std::` overloads instead.

## 2. Types

| Type             | Contents                    | Notes                                         |
|------------------|-----------------------------|-----------------------------------------------|
| `lobj_vec2`      | `x, y`                      | Texture coordinate (u, v)                     |
| `lobj_vec3`      | `x, y, z`                   | Point or direction                            |
| `lobj_vec4`      | `x, y, z, w`                | Homogeneous point/direction, or RGBA color    |
| `lobj_quat`      | `x, y, z, w`                | `w` is the scalar part; unit length for rotations |
| `lobj_mat3`      | `c[3]` of `lobj_vec3`       | Column major                                  |
| `lobj_mat4`      | `c[4]` of `lobj_vec4`       | Column major                                  |
| `lobj_transform` | `position`, `rotation`      | Rigid: rotate, then translate                 |
| `lobj_aabb`      | `min`, `max`                | Empty when any `min` component exceeds `max`  |

All non-integer values are `real` (design note §3), currently `float`. The
`<math.h>` calls (`lobj_real_sqrt`, `lobj_real_sin`, …) pick the matching
`float` / `double` / `long double` version with `_Generic`, so changing the
typedef in `real.h` needs no changes in this header.

## 3. Conventions

**Coordinates.** Right-handed, Y up, metric units. `lobj_vec3_cross(X, Y)` is
`Z`.

**Matrices are column major and act on column vectors:** `v' = M * v`.
`m.c[j]` is column *j*, so the element at row *i*, column *j* is
`m.c[j].<i>`. Use `lobj_mat3_row(&m, i)` to read a row.

**Composition reads right to left, for every type.** Applying the result of
`mul(a, b)` applies `b` first, then `a`. This holds for
`lobj_mat3_mul`, `lobj_mat4_mul`, `lobj_quat_mul` and `lobj_transform_mul`:

```c
/* Place a child in its compound, then the compound in the world: */
lobj_transform child_in_world = lobj_transform_mul(&compound_in_world, &child_in_compound);
```

**Rotations follow the right-hand rule.** A positive angle about an axis is
counter-clockwise when looking down the axis towards the origin: +90° about Y
takes X to −Z.

```c
lobj_result err;
lobj_quat q = lobj_quat_from_axis_angle(lobj_vec3_make(0, 1, 0), LOBJ_PI / 2, &err);
lobj_vec3 v = lobj_quat_rotate(q, lobj_vec3_make(1, 0, 0));   /* (0, 0, -1) */
```

**Passing and returning.** Following design note §3, structs larger than a
`vec4` (`mat3`, `mat4`, `transform`, `aabb`) are passed by `const` pointer.
Everything is returned by value, including matrices, matching the planned
`lobj_mass_props_from_shape` (design note §8).

## 4. Failure

Only four functions can fail: `lobj_vec3_normalize`, `lobj_quat_normalize`,
`lobj_quat_from_axis_angle` and `lobj_mat3_inverse`.
They follow the library-wide rule (design note §3): they take a
`lobj_result *err` and **always** write it. On failure they also:

- set `*err` to `LOBJ_ERR_INVALID_ARG`, and
- return a **zero** value (zero vector, zero quaternion or zero matrix).

They never return a "reasonable" guess such as the identity rotation, because
that would hide the error: a zero-initialized transform would silently become
a valid one. `lobj_quat_normalize` is the check design note §9.3 asks for when
storing compound child rotations:

```c
lobj_result err;
lobj_quat r = lobj_quat_normalize(child->local.rotation, &err);
if (err != LOBJ_OK) { /* zero or non-finite rotation: reject the child */ }
```

Every other function assumes valid input and does not check for NaN or
infinity. Use the `*_is_finite` helpers when inputs come from outside.

## 5. Extreme magnitudes

With `real` = `float`, intermediate results can underflow or overflow even
when the inputs and the true answer are representable. Design note §8 asks
that such inputs be handled by checking the computed result, not by
comparing against an epsilon. The math functions are written so that this
works.

**Normalizing** divides by the largest component before computing the length.
Without that, the squared length of `(3e-30, 0, 4e-30)` underflows to 0 and
that of `(3e30, 0, 4e30)` overflows to infinity, and both would wrongly fail.
With it, any non-zero finite vector normalizes, down to the smallest
subnormal float.

**Inverting a mat3** divides by the largest entry first and inverts the
scaled matrix, so the determinant stays near 1 for any well-conditioned
matrix. It then reports failure only if an entry of the actual inverse is not
finite:

| Matrix            | Determinant (float) | Result                         |
|-------------------|---------------------|--------------------------------|
| `diag(1e-20)`     | 0 (underflow)       | `diag(1e20)`: succeeds         |
| `diag(1e20)`      | ∞ (overflow)        | `diag(1e-20)`: succeeds        |
| `diag(1e-39)`     | 0                   | fails: 1e39 is beyond `float`  |
| any singular      | 0                   | fails                          |

This is what will let mass properties (design note §8, not yet implemented)
accept the inertia of a very small but valid shape.

`lobj_vec3_length` itself is not scaled and overflows for components beyond
about 1e19; use it for geometry at sensible scales.

## 6. Tolerant comparison

`lobj_real_approx_eq(a, b, eps)` tests `|a − b| <= eps · max(1, |a|, |b|)`:
an absolute tolerance near zero and a relative one for large values. The
`vec3` and `mat3` versions apply it to each component. NaN never compares
equal, and an infinity equals only the same infinity (otherwise it would make
the tolerance infinite and match any value). The tests use `eps = 1e-5` for `float`.

## 7. Bounding boxes

`lobj_aabb_empty()` returns `min = +∞`, `max = −∞`. It contains nothing, and
expanding it by any point gives a box around that point, so it is the
starting value when accumulating a box:

```c
lobj_aabb box = lobj_aabb_from_points(points, count);   /* empty if count == 0 */
```

Containment and overlap tests are **inclusive**: points on the boundary are
inside, and boxes that only touch overlap.

`lobj_aabb_transform` gives a box that contains the transformed box, but is
usually larger than the tightest box around the transformed *shape*.
`lobj_shape_world_aabb()` does better per shape ([shapes.md](shapes.md) §4).

## 8. Tests

`tests/test_math.c` is the specification for the numeric edge cases (design
note §10): NaN and infinite inputs, zero vectors and quaternions, singular
matrices, and `float` underflow and overflow. When a new edge case is found,
it gets a test there.
