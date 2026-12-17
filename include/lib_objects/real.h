/* Shared scalar type for all of the libraries/engines (design note §3, §5).
 * Deliberately not prefixed with lobj_: every library includes this one
 * header so `real` is only defined in one place. */
#ifndef REAL_H
#define REAL_H

typedef float real;

#endif /* REAL_H */
