/**
 * @file real.h
 * @brief Shared scalar type for all of the libraries/engines (design note §3, §5).
 *
 * Deliberately not prefixed with `lobj_`: every library includes this one
 * header so `real` is only defined in one place.
 */
#ifndef REAL_H
#define REAL_H

/** Scalar type for every non-integer number. Switchable to double. */
typedef float real;

#endif /* REAL_H */
