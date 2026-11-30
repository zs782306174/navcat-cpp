#pragma once

// Vector math used by navcat. Every function has a fixed operation order, so
// results are reproducible bit for bit (build with -ffp-contract=off).

#include <array>
#include <cmath>
#include <cstdint>
#include <limits>

namespace navcat {

using Vec2 = std::array<double, 2>;
using Vec3 = std::array<double, 3>;
/** [minX, minY, minZ, maxX, maxY, maxZ] */
using Box3 = std::array<double, 6>;

/** tolerance for approximate equality */
constexpr double EPSILON = 0.000001;
/** Number.MAX_VALUE */
constexpr double MAX_VALUE = std::numeric_limits<double>::max();
constexpr double INF = std::numeric_limits<double>::infinity();
constexpr double PI = 3.141592653589793;

/** JavaScript number semantics for operations whose C++ counterparts differ. */
namespace js {

/** Math.min(a, b): NaN propagates and -0 is smaller than +0. */
inline double min(double a, double b) {
#ifdef __wasm__
    // f64.min has exactly these semantics
    return __builtin_wasm_min_f64(a, b);
#else
    if (a != a || b != b) return std::numeric_limits<double>::quiet_NaN();
    if (a == b) return std::signbit(a) ? a : b;
    return a < b ? a : b;
#endif
}

/** Math.max(a, b): NaN propagates and +0 is larger than -0. */
inline double max(double a, double b) {
#ifdef __wasm__
    // f64.max has exactly these semantics
    return __builtin_wasm_max_f64(a, b);
#else
    if (a != a || b != b) return std::numeric_limits<double>::quiet_NaN();
    if (a == b) return std::signbit(a) ? b : a;
    return a > b ? a : b;
#endif
}

inline double min(double a, double b, double c) { return min(min(a, b), c); }
inline double max(double a, double b, double c) { return max(max(a, b), c); }

/** Number.isFinite */
inline bool isFinite(double v) { return std::isfinite(v); }

/** ToInt32, used by `x | 0`, `x & m`, `x >> n` on numbers. */
inline int32_t toInt32(double v) {
    if (v >= -2147483648.0 && v < 2147483648.0) return static_cast<int32_t>(v);
    if (!std::isfinite(v)) return 0;
    double m = std::fmod(std::trunc(v), 4294967296.0);
    if (m < 0) m += 4294967296.0;
    return static_cast<int32_t>(static_cast<uint32_t>(m));
}

/** ToUint32, used by `x >>> n`. */
inline uint32_t toUint32(double v) { return static_cast<uint32_t>(toInt32(v)); }

/** Math.round: rounds half towards +Infinity, keeps -0. */
inline double round(double x) {
    double c = std::ceil(x);
    if (c - 0.5 <= x) return c;
    return c - 1.0;
}

/** Math.hypot(a, b) using normalised Kahan summation. */
inline double hypot(double a, double b) {
    const bool aNaN = a != a;
    const bool bNaN = b != b;
    double absA = aNaN ? 0.0 : std::fabs(a);
    double absB = bNaN ? 0.0 : std::fabs(b);
    double maxValue = 0;
    if (absA > maxValue) maxValue = absA;
    if (absB > maxValue) maxValue = absB;
    if (maxValue == INF) return INF;
    if (aNaN || bNaN) return std::numeric_limits<double>::quiet_NaN();
    if (maxValue == 0) return 0;

    double sum = 0;
    double compensation = 0;
    const double values[2] = {absA, absB};
    for (double value : values) {
        const double n = value / maxValue;
        const double summand = n * n - compensation;
        const double preliminary = sum + summand;
        compensation = (preliminary - sum) - summand;
        sum = preliminary;
    }
    return std::sqrt(sum) * maxValue;
}

/** JavaScript `%` on numbers. */
inline double mod(double a, double b) { return std::fmod(a, b); }

/**
 * Math.cos / Math.sin computed with fdlibm 5.3, so results are the same on every platform.
 * Platform libms differ in the last bit for some inputs, which can flip a slope
 * test or an avoidance sample. Arguments beyond 2^19 * pi/2 need fdlibm's large
 * argument reduction, which is not implemented; those fall back to std::cos / std::sin.
 * Implemented in src/js_math.cpp.
 */
double cos(double x);
double sin(double x);

} // namespace js

/** clamp: Math.max(min, Math.min(max, value)) */
inline double clamp(double value, double minValue, double maxValue) { return js::max(minValue, js::min(maxValue, value)); }

namespace vec3 {

inline Vec3 create() { return {0, 0, 0}; }

inline Vec3& set(Vec3& out, double x, double y, double z) {
    out[0] = x;
    out[1] = y;
    out[2] = z;
    return out;
}

inline Vec3& copy(Vec3& out, const Vec3& a) {
    out = a;
    return out;
}

inline Vec3& fromBuffer(Vec3& out, const double* buffer, int startIndex) {
    out[0] = buffer[startIndex];
    out[1] = buffer[startIndex + 1];
    out[2] = buffer[startIndex + 2];
    return out;
}

inline Vec3& add(Vec3& out, const Vec3& a, const Vec3& b) {
    out[0] = a[0] + b[0];
    out[1] = a[1] + b[1];
    out[2] = a[2] + b[2];
    return out;
}

inline Vec3& subtract(Vec3& out, const Vec3& a, const Vec3& b) {
    out[0] = a[0] - b[0];
    out[1] = a[1] - b[1];
    out[2] = a[2] - b[2];
    return out;
}

inline Vec3& min(Vec3& out, const Vec3& a, const Vec3& b) {
    out[0] = js::min(a[0], b[0]);
    out[1] = js::min(a[1], b[1]);
    out[2] = js::min(a[2], b[2]);
    return out;
}

inline Vec3& max(Vec3& out, const Vec3& a, const Vec3& b) {
    out[0] = js::max(a[0], b[0]);
    out[1] = js::max(a[1], b[1]);
    out[2] = js::max(a[2], b[2]);
    return out;
}

inline Vec3& scale(Vec3& out, const Vec3& a, double s) {
    out[0] = a[0] * s;
    out[1] = a[1] * s;
    out[2] = a[2] * s;
    return out;
}

inline Vec3& scaleAndAdd(Vec3& out, const Vec3& a, const Vec3& b, double s) {
    out[0] = a[0] + b[0] * s;
    out[1] = a[1] + b[1] * s;
    out[2] = a[2] + b[2] * s;
    return out;
}

inline double distance(const Vec3& a, const Vec3& b) {
    const double x = b[0] - a[0];
    const double y = b[1] - a[1];
    const double z = b[2] - a[2];
    return std::sqrt(x * x + y * y + z * z);
}

inline double squaredDistance(const Vec3& a, const Vec3& b) {
    const double x = b[0] - a[0];
    const double y = b[1] - a[1];
    const double z = b[2] - a[2];
    return x * x + y * y + z * z;
}

inline double length(const Vec3& a) { return std::sqrt(a[0] * a[0] + a[1] * a[1] + a[2] * a[2]); }

inline double squaredLength(const Vec3& a) { return a[0] * a[0] + a[1] * a[1] + a[2] * a[2]; }

inline Vec3& normalize(Vec3& out, const Vec3& a) {
    double len = a[0] * a[0] + a[1] * a[1] + a[2] * a[2];
    if (len > 0) len = 1 / std::sqrt(len);
    out[0] = a[0] * len;
    out[1] = a[1] * len;
    out[2] = a[2] * len;
    return out;
}

inline double dot(const Vec3& a, const Vec3& b) { return a[0] * b[0] + a[1] * b[1] + a[2] * b[2]; }

inline Vec3& cross(Vec3& out, const Vec3& a, const Vec3& b) {
    const double ax = a[0], ay = a[1], az = a[2];
    const double bx = b[0], by = b[1], bz = b[2];
    out[0] = ay * bz - az * by;
    out[1] = az * bx - ax * bz;
    out[2] = ax * by - ay * bx;
    return out;
}

inline Vec3& lerp(Vec3& out, const Vec3& a, const Vec3& b, double t) {
    const double ax = a[0], ay = a[1], az = a[2];
    out[0] = ax + t * (b[0] - ax);
    out[1] = ay + t * (b[1] - ay);
    out[2] = az + t * (b[2] - az);
    return out;
}

/** approximate equality, relative to the larger magnitude (at least 1) */
inline bool equals(const Vec3& a, const Vec3& b) {
    return std::fabs(a[0] - b[0]) <= EPSILON * js::max(1.0, std::fabs(a[0]), std::fabs(b[0])) &&
           std::fabs(a[1] - b[1]) <= EPSILON * js::max(1.0, std::fabs(a[1]), std::fabs(b[1])) &&
           std::fabs(a[2] - b[2]) <= EPSILON * js::max(1.0, std::fabs(a[2]), std::fabs(b[2]));
}

inline bool exactEquals(const Vec3& a, const Vec3& b) { return a[0] == b[0] && a[1] == b[1] && a[2] == b[2]; }

inline bool finite(const Vec3& a) { return std::isfinite(a[0]) && std::isfinite(a[1]) && std::isfinite(a[2]); }

} // namespace vec3

namespace vec2 {

inline Vec2 create() { return {0, 0}; }

inline Vec2& set(Vec2& out, double x, double y) {
    out[0] = x;
    out[1] = y;
    return out;
}

inline Vec2& add(Vec2& out, const Vec2& a, const Vec2& b) {
    out[0] = a[0] + b[0];
    out[1] = a[1] + b[1];
    return out;
}

inline Vec2& subtract(Vec2& out, const Vec2& a, const Vec2& b) {
    out[0] = a[0] - b[0];
    out[1] = a[1] - b[1];
    return out;
}

inline double distance(const Vec2& a, const Vec2& b) {
    const double x = b[0] - a[0];
    const double y = b[1] - a[1];
    return std::sqrt(x * x + y * y);
}

inline double dot(const Vec2& a, const Vec2& b) { return a[0] * b[0] + a[1] * b[1]; }

inline bool equals(const Vec2& a, const Vec2& b) {
    return std::fabs(a[0] - b[0]) <= EPSILON * js::max(1.0, std::fabs(a[0]), std::fabs(b[0])) &&
           std::fabs(a[1] - b[1]) <= EPSILON * js::max(1.0, std::fabs(a[1]), std::fabs(b[1]));
}

inline bool finite(const Vec2& a) { return std::isfinite(a[0]) && std::isfinite(a[1]); }

} // namespace vec2

namespace box3 {

/** empty box: min = +Infinity, max = -Infinity */
inline Box3 create() { return {INF, INF, INF, -INF, -INF, -INF}; }

inline Box3& set(Box3& out, double minX, double minY, double minZ, double maxX, double maxY, double maxZ) {
    out = {minX, minY, minZ, maxX, maxY, maxZ};
    return out;
}

inline Vec3& min(Vec3& out, const Box3& box) {
    out[0] = box[0];
    out[1] = box[1];
    out[2] = box[2];
    return out;
}

inline Vec3& max(Vec3& out, const Box3& box) {
    out[0] = box[3];
    out[1] = box[4];
    out[2] = box[5];
    return out;
}

inline bool intersectsBox3(const Box3& a, const Box3& b) {
    return a[0] <= b[3] && a[3] >= b[0] && a[1] <= b[4] && a[4] >= b[1] && a[2] <= b[5] && a[5] >= b[2];
}

} // namespace box3

struct Circle {
    Vec2 center{0, 0};
    double radius = 0;
};

/** circumcircle: computed relative to `a` to limit precision loss. */
inline Circle& circumcircle(Circle& out, const Vec2& a, const Vec2& b, const Vec2& c) {
    Vec2 v1{0, 0};
    Vec2 v2;
    Vec2 v3;
    vec2::subtract(v2, b, a);
    vec2::subtract(v3, c, a);
    vec2::subtract(v2, v2, v1);
    vec2::subtract(v3, v3, v1);
    const double cp = v2[0] * v3[1] - v2[1] * v3[0];
    if (std::fabs(cp) > EPSILON) {
        const double v1Sq = vec2::dot(v1, v1);
        const double v2Sq = vec2::dot(v2, v2);
        const double v3Sq = vec2::dot(v3, v3);
        out.center[0] = (v1Sq * (v2[1] - v3[1]) + v2Sq * (v3[1] - v1[1]) + v3Sq * (v1[1] - v2[1])) / (2 * cp);
        out.center[1] = (v1Sq * (v3[0] - v2[0]) + v2Sq * (v1[0] - v3[0]) + v3Sq * (v2[0] - v1[0])) / (2 * cp);
        const double r = vec2::distance(out.center, v1);
        vec2::add(out.center, out.center, a);
        out.radius = r;
        return out;
    }
    out.center = a;
    out.radius = 0;
    return out;
}

} // namespace navcat
