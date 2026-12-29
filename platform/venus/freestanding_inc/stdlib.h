#ifndef S9_FREESTANDING_STDLIB_H
#define S9_FREESTANDING_STDLIB_H

static inline int abs(int x) {
    return (x < 0) ? -x : x;
}

#endif /* S9_FREESTANDING_STDLIB_H */
