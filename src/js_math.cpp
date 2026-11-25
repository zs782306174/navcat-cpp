#include <cstring>

#include "navcat/math.h"

namespace navcat {

namespace {

// fdlibm 5.3 as ported in V8's src/base/ieee754.cc, see js::cos / js::sin in math.h

inline uint64_t bitsOf(double d) {
    uint64_t b;
    std::memcpy(&b, &d, sizeof(b));
    return b;
}
inline int32_t highWord(double d) { return int32_t(bitsOf(d) >> 32); }
inline double fromHighWord(uint32_t hi) {
    const uint64_t b = uint64_t(hi) << 32;
    double d;
    std::memcpy(&d, &b, sizeof(d));
    return d;
}

/* kernel cos function on [-pi/4, pi/4] */
double kernelCos(double x, double y) {
    constexpr double one = 1.00000000000000000000e+00;
    constexpr double C1 = 4.16666666666666019037e-02;  /* 0x3FA55555, 0x5555554C */
    constexpr double C2 = -1.38888888888741095749e-03; /* 0xBF56C16C, 0x16C15177 */
    constexpr double C3 = 2.48015872894767294178e-05;  /* 0x3EFA01A0, 0x19CB1590 */
    constexpr double C4 = -2.75573143513906633035e-07; /* 0xBE927E4F, 0x809C52AD */
    constexpr double C5 = 2.08757232129817482790e-09;  /* 0x3E21EE9E, 0xBDB4B1C4 */
    constexpr double C6 = -1.13596475577881948265e-11; /* 0xBDA8FAE9, 0xBE8838D4 */

    const int32_t ix = highWord(x) & 0x7fffffff; /* ix = |x|'s high word */
    if (ix < 0x3e400000) {                       /* if x < 2**27 */
        if (int32_t(x) == 0) return one;         /* generate inexact */
    }
    const double z = x * x;
    const double r = z * (C1 + z * (C2 + z * (C3 + z * (C4 + z * (C5 + z * C6)))));
    if (ix < 0x3fd33333) { /* if |x| < 0.3 */
        return one - (0.5 * z - (z * r - x * y));
    }
    double qx;
    if (ix > 0x3fe90000) { /* x > 0.78125 */
        qx = 0.28125;
    } else {
        qx = fromHighWord(uint32_t(ix - 0x00200000)); /* x/4 */
    }
    const double iz = 0.5 * z - qx;
    const double a = one - qx;
    return a - (iz - (z * r - x * y));
}

/* kernel sin function on [-pi/4, pi/4], iy = 1 when y is not zero */
double kernelSin(double x, double y, int iy) {
    constexpr double half = 5.00000000000000000000e-01;
    constexpr double S1 = -1.66666666666666324348e-01; /* 0xBFC55555, 0x55555549 */
    constexpr double S2 = 8.33333333332248946124e-03;  /* 0x3F811111, 0x1110F8A6 */
    constexpr double S3 = -1.98412698298579493134e-04; /* 0xBF2A01A0, 0x19C161D5 */
    constexpr double S4 = 2.75573137070700676789e-06;  /* 0x3EC71DE3, 0x57B1FE7D */
    constexpr double S5 = -2.50507602534068634195e-08; /* 0xBE5AE5E6, 0x8A2B9CEB */
    constexpr double S6 = 1.58969099521155010221e-10;  /* 0x3DE5D93A, 0x5ACFD57C */

    const int32_t ix = highWord(x) & 0x7fffffff; /* high word of x */
    if (ix < 0x3e400000) {                       /* |x| < 2**-27 */
        if (int32_t(x) == 0) return x;           /* generate inexact */
    }
    const double z = x * x;
    const double v = z * x;
    const double r = S2 + z * (S3 + z * (S4 + z * (S5 + z * S6)));
    if (iy == 0) return x + v * (S1 + z * r);
    return x - ((z * (half * y - v * r) - y) - v * S1);
}

/* x - n * pi/2 as y[0] + y[1] for |x| <= 2^19 * pi/2. Returns false for larger arguments */
bool remPio2(double x, double* y, int32_t& n) {
    static const int32_t npio2_hw[] = {
        0x3FF921FB, 0x400921FB, 0x4012D97C, 0x401921FB, 0x401F6A7A, 0x4022D97C, 0x4025FDBB, 0x402921FB,
        0x402C463A, 0x402F6A7A, 0x4031475C, 0x4032D97C, 0x40346B9C, 0x4035FDBB, 0x40378FDB, 0x403921FB,
        0x403AB41B, 0x403C463A, 0x403DD85A, 0x403F6A7A, 0x40407E4C, 0x4041475C, 0x4042106C, 0x4042D97C,
        0x4043A28C, 0x40446B9C, 0x404534AC, 0x4045FDBB, 0x4046C6CB, 0x40478FDB, 0x404858EB, 0x404921FB,
    };
    constexpr double half = 5.00000000000000000000e-01;
    constexpr double invpio2 = 6.36619772367581382433e-01; /* 0x3FE45F30, 0x6DC9C883 */
    constexpr double pio2_1 = 1.57079632673412561417e+00;  /* 0x3FF921FB, 0x54400000 */
    constexpr double pio2_1t = 6.07710050650619224932e-11; /* 0x3DD0B461, 0x1A626331 */
    constexpr double pio2_2 = 6.07710050630396597660e-11;  /* 0x3DD0B461, 0x1A600000 */
    constexpr double pio2_2t = 2.02226624879595063154e-21; /* 0x3BA3198A, 0x2E037073 */
    constexpr double pio2_3 = 2.02226624871116645580e-21;  /* 0x3BA3198A, 0x2E000000 */
    constexpr double pio2_3t = 8.47842766036889956997e-32; /* 0x397B839A, 0x252049C1 */

    const int32_t hx = highWord(x);
    const int32_t ix = hx & 0x7fffffff;
    if (ix <= 0x3fe921fb) { /* |x| ~<= pi/4, no need for reduction */
        y[0] = x;
        y[1] = 0;
        n = 0;
        return true;
    }
    if (ix < 0x4002d97c) { /* |x| < 3pi/4, special case with n=+-1 */
        double z;
        if (hx > 0) {
            z = x - pio2_1;
            if (ix != 0x3ff921fb) { /* 33+53 bit pi is good enough */
                y[0] = z - pio2_1t;
                y[1] = (z - y[0]) - pio2_1t;
            } else { /* near pi/2, use 33+33+53 bit pi */
                z -= pio2_2;
                y[0] = z - pio2_2t;
                y[1] = (z - y[0]) - pio2_2t;
            }
            n = 1;
        } else { /* negative x */
            z = x + pio2_1;
            if (ix != 0x3ff921fb) {
                y[0] = z + pio2_1t;
                y[1] = (z - y[0]) + pio2_1t;
            } else {
                z += pio2_2;
                y[0] = z + pio2_2t;
                y[1] = (z - y[0]) + pio2_2t;
            }
            n = -1;
        }
        return true;
    }
    if (ix > 0x413921fb) return false; /* large arguments: __kernel_rem_pio2 is not ported */

    /* medium size */
    double t = std::fabs(x);
    const int32_t nn = int32_t(t * invpio2 + half);
    const double fn = double(nn);
    double r = t - fn * pio2_1;
    double w = fn * pio2_1t; /* 1st round good to 85 bit */
    if (nn < 32 && ix != npio2_hw[nn - 1]) {
        y[0] = r - w; /* quick check no cancellation */
    } else {
        const int32_t j = ix >> 20;
        y[0] = r - w;
        int32_t i = j - ((highWord(y[0]) >> 20) & 0x7ff);
        if (i > 16) { /* 2nd iteration needed, good to 118 */
            t = r;
            w = fn * pio2_2;
            r = t - w;
            w = fn * pio2_2t - ((t - r) - w);
            y[0] = r - w;
            i = j - ((highWord(y[0]) >> 20) & 0x7ff);
            if (i > 49) { /* 3rd iteration need, 151 bits acc */
                t = r;
                w = fn * pio2_3;
                r = t - w;
                w = fn * pio2_3t - ((t - r) - w);
                y[0] = r - w;
            }
        }
    }
    y[1] = (r - y[0]) - w;
    if (hx < 0) {
        y[0] = -y[0];
        y[1] = -y[1];
        n = -nn;
    } else {
        n = nn;
    }
    return true;
}

} // namespace

namespace js {

double cos(double x) {
    const int32_t ix = highWord(x) & 0x7fffffff;
    if (ix <= 0x3fe921fb) return kernelCos(x, 0.0); /* |x| ~< pi/4 */
    if (ix >= 0x7ff00000) return x - x;             /* cos(Inf or NaN) is NaN */

    double y[2];
    int32_t n;
    if (!remPio2(x, y, n)) return std::cos(x);
    switch (n & 3) {
    case 0:
        return kernelCos(y[0], y[1]);
    case 1:
        return -kernelSin(y[0], y[1], 1);
    case 2:
        return -kernelCos(y[0], y[1]);
    default:
        return kernelSin(y[0], y[1], 1);
    }
}

double sin(double x) {
    const int32_t ix = highWord(x) & 0x7fffffff;
    if (ix <= 0x3fe921fb) return kernelSin(x, 0.0, 0); /* |x| ~< pi/4 */
    if (ix >= 0x7ff00000) return x - x;                /* sin(Inf or NaN) is NaN */

    double y[2];
    int32_t n;
    if (!remPio2(x, y, n)) return std::sin(x);
    switch (n & 3) {
    case 0:
        return kernelSin(y[0], y[1], 1);
    case 1:
        return kernelCos(y[0], y[1]);
    case 2:
        return -kernelSin(y[0], y[1], 1);
    default:
        return -kernelCos(y[0], y[1]);
    }
}

} // namespace js

} // namespace navcat
