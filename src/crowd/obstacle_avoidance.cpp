#include "navcat/crowd.h"

namespace navcat::obstacle_avoidance {

namespace {

constexpr double DT_PI = PI;

/** grows `source` to `capacity`, zero filling the new entries */
void growFloat64(std::vector<double>& source, int capacity) { source.resize(size_t(capacity), 0.0); }

/** Helper function to calculate 2D distance. */
double vdist2D(double ax, double az, double bx, double bz) {
    const double dx = bx - ax;
    const double dz = bz - az;
    return std::sqrt(dx * dx + dz * dz);
}

/** Prepares obstacles for sampling: side information and the per-solve terms of processSample. */
void prepareObstacles(ObstacleAvoidanceQuery& query, const Vec3& pos, double rad, const Vec3& vel, const Vec3& dvel) {
    const double desiredSpeed = std::sqrt(dvel[0] * dvel[0] + dvel[2] * dvel[2]);

    // prepare circular obstacles
    for (int i = 0; i < query.circleCount; i++) {
        const size_t index = size_t(i);
        const double positionX = query.circlePositionX[index];
        const double positionZ = query.circlePositionZ[index];
        const double desiredVelocityX = query.circleDesiredVelocityX[index];
        const double desiredVelocityZ = query.circleDesiredVelocityZ[index];
        double directionX = positionX - pos[0];
        const double directionY = query.circlePositionY[index] - pos[1];
        double directionZ = positionZ - pos[2];
        const double directionLength = std::sqrt(directionX * directionX + directionY * directionY + directionZ * directionZ);
        if (directionLength > 0) {
            const double inverseLength = 1 / directionLength;
            directionX *= inverseLength;
            directionZ *= inverseLength;
        }

        query.circleDirectionX[index] = directionX;
        query.circleDirectionZ[index] = directionZ;

        const double relativeDesiredX = desiredVelocityX - dvel[0];
        const double relativeDesiredZ = desiredVelocityZ - dvel[2];
        // triArea2D(origin, direction, relativeDesired), matching dtTriArea2D
        const double a = relativeDesiredX * directionZ - directionX * relativeDesiredZ;
        if (a < 0.01) {
            query.circleNormalX[index] = -directionZ;
            query.circleNormalZ[index] = directionX;
        } else {
            query.circleNormalX[index] = directionZ;
            query.circleNormalZ[index] = -directionX;
        }

        const double offsetX = positionX - pos[0];
        const double offsetZ = positionZ - pos[2];
        const double combinedRadius = rad + query.circleRadius[index];
        query.circleOffsetX[index] = offsetX;
        query.circleOffsetZ[index] = offsetZ;
        query.circleDistanceTerm[index] = offsetX * offsetX + offsetZ * offsetZ - combinedRadius * combinedRadius;

        // A neighbour ahead (within 60 degrees of the desired direction) that walks the
        // same way (desired velocities within 60 degrees) does not make room for the
        // agents behind it, so it gets a plain velocity obstacle instead of the
        // reciprocal one. The reciprocal one makes a follower hold back behind a leader
        // that is driving away, so a group starting from rest stretches out.
        const double otherSpeed = std::sqrt(desiredVelocityX * desiredVelocityX + desiredVelocityZ * desiredVelocityZ);
        const bool leads = desiredSpeed > 0.01 && otherSpeed > 0.01 &&
                           directionX * dvel[0] + directionZ * dvel[2] > 0.5 * desiredSpeed &&
                           desiredVelocityX * dvel[0] + desiredVelocityZ * dvel[2] > 0.5 * desiredSpeed * otherSpeed;
        query.circleVelocityScale[index] = leads ? 1 : 2;
        query.circleOwnVelocityX[index] = leads ? 0 : vel[0];
        query.circleOwnVelocityZ[index] = leads ? 0 : vel[2];
    }

    // prepare segment obstacles
    for (int i = 0; i < query.segmentCount; i++) {
        const size_t index = size_t(i);
        const double startX = query.segmentStartX[index];
        const double startZ = query.segmentStartZ[index];
        const double endX = query.segmentEndX[index];
        const double endZ = query.segmentEndZ[index];
        const double deltaX = endX - startX;
        const double deltaZ = endZ - startZ;
        const double offsetX = pos[0] - startX;
        const double offsetZ = pos[2] - startZ;
        const double lengthSqr = deltaX * deltaX + deltaZ * deltaZ;
        double t = deltaX * offsetX + deltaZ * offsetZ;
        if (lengthSqr > 0) t /= lengthSqr;
        t = js::max(0, js::min(1, t));
        const double distanceX = offsetX - t * deltaX;
        const double distanceZ = offsetZ - t * deltaZ;
        const bool touch = distanceX * distanceX + distanceZ * distanceZ < 0.0001;

        query.segmentTouch[index] = touch ? 1 : 0;
        query.segmentDirectionX[index] = deltaX;
        query.segmentDirectionZ[index] = deltaZ;
        query.segmentOffsetX[index] = offsetX;
        query.segmentOffsetZ[index] = offsetZ;
        query.segmentRayNumerator[index] = deltaX * offsetZ - deltaZ * offsetX;
    }
}

/** Process a velocity sample and calculate its penalty. */
double processSample(const ObstacleAvoidanceQuery& query, double vcandX, double vcandZ, double velX, double velZ, double dvelX,
                     double dvelZ, double minPenalty) {
    const ObstacleAvoidanceParams& params = query.params;

    // penalty for straying away from desired and current velocities
    const double vpen = params.weightDesVel * (vdist2D(vcandX, vcandZ, dvelX, dvelZ) * query.invVmax);
    const double vcpen = params.weightCurVel * (vdist2D(vcandX, vcandZ, velX, velZ) * query.invVmax);

    // find threshold hit time to bail out based on early out penalty
    const double minPen = minPenalty - vpen - vcpen;
    const double tThreshold = (params.weightToi / minPen - 0.1) * params.horizTime;
    if (tThreshold - params.horizTime > -std::numeric_limits<double>::epsilon()) {
        return minPenalty; // already too much
    }

    // find min time of impact and exit amongst all obstacles
    double tmin = params.horizTime;
    double side = 0;
    int nside = 0;

    // check circular obstacles
    for (int i = 0; i < query.circleCount; i++) {
        const size_t index = size_t(i);
        // RVO (Reciprocal Velocity Obstacles), or a plain velocity obstacle for a
        // neighbour ahead walking the same way (see prepareObstacles)
        const double relativeVelocityX =
            vcandX * query.circleVelocityScale[index] - query.circleOwnVelocityX[index] - query.circleVelocityX[index];
        const double relativeVelocityZ =
            vcandZ * query.circleVelocityScale[index] - query.circleOwnVelocityZ[index] - query.circleVelocityZ[index];

        // side bias
        const double directionDot =
            query.circleDirectionX[index] * relativeVelocityX + query.circleDirectionZ[index] * relativeVelocityZ;
        const double normalDot = query.circleNormalX[index] * relativeVelocityX + query.circleNormalZ[index] * relativeVelocityZ;
        side += js::max(0, js::min(1, js::min(directionDot * 0.5 + 0.5, normalDot * 2)));
        nside++;

        const double a = relativeVelocityX * relativeVelocityX + relativeVelocityZ * relativeVelocityZ;
        if (a < 0.0001) continue;
        const double b = relativeVelocityX * query.circleOffsetX[index] + relativeVelocityZ * query.circleOffsetZ[index];
        const double c = query.circleDistanceTerm[index];
        const double discriminant = b * b - a * c;
        if (discriminant < 0) continue;

        // Only an impact before tmin matters, which is ruled out here without the
        // square root and division: overlapping circles (c < 0) give
        // (sqrt(D) - b) / 2a below, approaching ones (b >= 0) give
        // (b - sqrt(D)) / a, and circles moving apart never hit.
        if (c < 0) {
            const double q = 2 * a * tmin + b;
            if (q <= 0 || discriminant >= q * q) continue;
        } else {
            if (b < 0) continue;
            const double p = b - a * tmin;
            if (p >= 0 && p * p >= discriminant) continue;
        }

        const double inverseA = 1 / a;
        const double root = std::sqrt(discriminant);
        double htmin = (b - root) * inverseA;
        const double htmax = (b + root) * inverseA;

        // handle overlapping obstacles
        if (htmin < 0.0 && htmax > 0.0) {
            // avoid more when overlapped
            htmin = -htmin * 0.5;
        }

        if (htmin >= 0.0) {
            // the closest obstacle is somewhere ahead of us
            if (htmin < tmin) {
                tmin = htmin;
                if (tmin < tThreshold) {
                    return minPenalty;
                }
            }
        }
    }

    // check segment obstacles
    for (int i = 0; i < query.segmentCount; i++) {
        const size_t index = size_t(i);
        double htmin = 0;
        const double segmentDirectionX = query.segmentDirectionX[index];
        const double segmentDirectionZ = query.segmentDirectionZ[index];

        if (query.segmentTouch[index] != 0) {
            // special case when agent is very close to segment
            // if the velocity is pointing towards the segment, no collision.
            if (-segmentDirectionZ * vcandX + segmentDirectionX * vcandZ < 0.0) continue;

            // else immediate collision.
            htmin = 0.0;
        } else {
            const double offsetX = query.segmentOffsetX[index];
            const double offsetZ = query.segmentOffsetZ[index];
            const double determinant = vcandX * segmentDirectionZ - vcandZ * segmentDirectionX;
            if (std::fabs(determinant) < 1e-6) continue;
            // rayTime = rayNumerator / determinant and segmentTime must lie in [0, 1]
            // and 2 * rayTime below tmin, which is ruled out here without the division
            const double rayNumerator = query.segmentRayNumerator[index];
            const double segmentNumerator = vcandX * offsetZ - vcandZ * offsetX;
            if (determinant > 0) {
                if (rayNumerator < 0 || rayNumerator > determinant || segmentNumerator < 0 || segmentNumerator > determinant)
                    continue;
                if (!(rayNumerator * 2 < tmin * determinant)) continue;
            } else {
                if (rayNumerator > 0 || rayNumerator < determinant || segmentNumerator > 0 || segmentNumerator < determinant)
                    continue;
                if (!(rayNumerator * 2 > tmin * determinant)) continue;
            }
            const double inverseDeterminant = 1 / determinant;
            const double rayTime = rayNumerator * inverseDeterminant;
            if (rayTime < 0 || rayTime > 1) continue;
            const double segmentTime = segmentNumerator * inverseDeterminant;
            if (segmentTime < 0 || segmentTime > 1) continue;
            htmin = rayTime;
        }

        // avoid less when facing walls
        htmin *= 2.0;

        // track nearest obstacle
        if (htmin < tmin) {
            tmin = htmin;
            if (tmin < tThreshold) {
                return minPenalty;
            }
        }
    }

    // normalize side bias
    if (nside > 0) {
        side /= nside;
    }

    const double spen = params.weightSide * side;
    const double tpen = params.weightToi * (1.0 / (0.1 + tmin * query.invHorizTime));

    const double penalty = vpen + vcpen + spen + tpen;

    return penalty;
}

/** Normalize a 2D vector (ignoring Y component). */
void normalize2D(Vec3& v) {
    const double d = std::sqrt(v[0] * v[0] + v[2] * v[2]);
    if (d == 0) return;
    const double invD = 1.0 / d;
    v[0] *= invD;
    v[2] *= invD;
}

} // namespace

ObstacleAvoidanceQuery createObstacleAvoidanceQuery(int maxCircles, int maxSegments) {
    ObstacleAvoidanceQuery query;
    const size_t circles = size_t(maxCircles > 0 ? maxCircles : 0);
    const size_t segments = size_t(maxSegments > 0 ? maxSegments : 0);
    query.maxCircles = maxCircles;
    query.maxSegments = maxSegments;
    query.circleCount = 0;
    query.segmentCount = 0;
    query.circlePositionX.assign(circles, 0.0);
    query.circlePositionY.assign(circles, 0.0);
    query.circlePositionZ.assign(circles, 0.0);
    query.circleVelocityX.assign(circles, 0.0);
    query.circleVelocityZ.assign(circles, 0.0);
    query.circleDesiredVelocityX.assign(circles, 0.0);
    query.circleDesiredVelocityZ.assign(circles, 0.0);
    query.circleRadius.assign(circles, 0.0);
    query.circleDirectionX.assign(circles, 0.0);
    query.circleDirectionZ.assign(circles, 0.0);
    query.circleNormalX.assign(circles, 0.0);
    query.circleNormalZ.assign(circles, 0.0);
    query.circleOffsetX.assign(circles, 0.0);
    query.circleOffsetZ.assign(circles, 0.0);
    query.circleDistanceTerm.assign(circles, 0.0);
    query.circleVelocityScale.assign(circles, 2.0);
    query.circleOwnVelocityX.assign(circles, 0.0);
    query.circleOwnVelocityZ.assign(circles, 0.0);
    query.segmentStartX.assign(segments, 0.0);
    query.segmentStartZ.assign(segments, 0.0);
    query.segmentEndX.assign(segments, 0.0);
    query.segmentEndZ.assign(segments, 0.0);
    query.segmentTouch.assign(segments, 0);
    query.segmentDirectionX.assign(segments, 0.0);
    query.segmentDirectionZ.assign(segments, 0.0);
    query.segmentOffsetX.assign(segments, 0.0);
    query.segmentOffsetZ.assign(segments, 0.0);
    query.segmentRayNumerator.assign(segments, 0.0);
    return query;
}

void setObstacleAvoidanceCircleCapacity(ObstacleAvoidanceQuery& query, double maxCircles) {
    const double normalized = js::isFinite(maxCircles) ? js::max(0, std::floor(maxCircles)) : 0;
    // anything near this size cannot be allocated anyway
    const int capacity = normalized > double(1 << 30) ? (1 << 30) : int(normalized);
    if (size_t(capacity) > query.circlePositionX.size()) {
        growFloat64(query.circlePositionX, capacity);
        growFloat64(query.circlePositionY, capacity);
        growFloat64(query.circlePositionZ, capacity);
        growFloat64(query.circleVelocityX, capacity);
        growFloat64(query.circleVelocityZ, capacity);
        growFloat64(query.circleDesiredVelocityX, capacity);
        growFloat64(query.circleDesiredVelocityZ, capacity);
        growFloat64(query.circleRadius, capacity);
        growFloat64(query.circleDirectionX, capacity);
        growFloat64(query.circleDirectionZ, capacity);
        growFloat64(query.circleNormalX, capacity);
        growFloat64(query.circleNormalZ, capacity);
        growFloat64(query.circleOffsetX, capacity);
        growFloat64(query.circleOffsetZ, capacity);
        growFloat64(query.circleDistanceTerm, capacity);
        growFloat64(query.circleVelocityScale, capacity);
        growFloat64(query.circleOwnVelocityX, capacity);
        growFloat64(query.circleOwnVelocityZ, capacity);
    }

    query.maxCircles = capacity;
    if (query.circleCount > capacity) query.circleCount = capacity;
}

void resetObstacleAvoidanceQuery(ObstacleAvoidanceQuery& query) {
    query.circleCount = 0;
    query.segmentCount = 0;
}

void addCircleObstacleValues(ObstacleAvoidanceQuery& query, double positionX, double positionY, double positionZ, double radius,
                             double velocityX, double velocityZ, double desiredVelocityX, double desiredVelocityZ) {
    if (query.circleCount >= query.maxCircles) return;

    const size_t index = size_t(query.circleCount);
    query.circlePositionX[index] = positionX;
    query.circlePositionY[index] = positionY;
    query.circlePositionZ[index] = positionZ;
    query.circleVelocityX[index] = velocityX;
    query.circleVelocityZ[index] = velocityZ;
    query.circleDesiredVelocityX[index] = desiredVelocityX;
    query.circleDesiredVelocityZ[index] = desiredVelocityZ;
    query.circleRadius[index] = radius;

    query.circleCount++;
}

void addCircleObstacle(ObstacleAvoidanceQuery& query, const Vec3& pos, double rad, const Vec3& vel, const Vec3& dvel) {
    // the circle arrays are the only storage; prepareObstacles reads the values straight from them
    addCircleObstacleValues(query, pos[0], pos[1], pos[2], rad, vel[0], vel[2], dvel[0], dvel[2]);
}

void addSegmentObstacleValues(ObstacleAvoidanceQuery& query, double startX, double startZ, double endX, double endZ) {
    if (query.segmentCount >= query.maxSegments) return;

    const size_t index = size_t(query.segmentCount);
    query.segmentStartX[index] = startX;
    query.segmentStartZ[index] = startZ;
    query.segmentEndX[index] = endX;
    query.segmentEndZ[index] = endZ;
    query.segmentTouch[index] = 0;

    query.segmentCount++;
}

void addSegmentObstacle(ObstacleAvoidanceQuery& query, const Vec3& p, const Vec3& q) {
    addSegmentObstacleValues(query, p[0], p[2], q[0], q[2]);
}

int sampleVelocityGrid(ObstacleAvoidanceQuery& query, const Vec3& pos, double rad, double vmax, const Vec3& vel, const Vec3& dvel,
                       const ObstacleAvoidanceParams& params, Vec3& outVelocity) {
    prepareObstacles(query, pos, rad, vel, dvel);

    query.params = params;
    query.invHorizTime = 1.0 / query.params.horizTime;
    query.vmax = vmax;
    query.invVmax = vmax > 0 ? 1.0 / vmax : MAX_VALUE;

    Vec3 nvel{0, 0, 0};

    const double cvx = dvel[0] * params.velBias;
    const double cvz = dvel[2] * params.velBias;
    const double cs = (vmax * 2 * (1 - params.velBias)) / (params.gridSize - 1);
    const double half = (params.gridSize - 1) * cs * 0.5;

    double minPenalty = MAX_VALUE;
    int ns = 0;

    // pre-compute vmax squared for bounds checking
    const double vmaxPlusHalfCs = vmax + cs / 2;
    const double vmaxSqr = vmaxPlusHalfCs * vmaxPlusHalfCs;

    for (int y = 0; y < params.gridSize; ++y) {
        for (int x = 0; x < params.gridSize; ++x) {
            const double vcandX = cvx + x * cs - half;
            const double vcandZ = cvz + y * cs - half;

            if (vcandX * vcandX + vcandZ * vcandZ > vmaxSqr) {
                continue;
            }

            const double penalty = processSample(query, vcandX, vcandZ, vel[0], vel[2], dvel[0], dvel[2], minPenalty);
            ns++;

            if (penalty < minPenalty) {
                minPenalty = penalty;
                nvel[0] = vcandX;
                nvel[1] = 0;
                nvel[2] = vcandZ;
            }
        }
    }

    outVelocity = nvel;
    return ns;
}

int sampleVelocityAdaptive(ObstacleAvoidanceQuery& query, const Vec3& pos, double rad, double vmax, const Vec3& vel,
                           const Vec3& dvel, const ObstacleAvoidanceParams& params, Vec3& outVelocity) {
    prepareObstacles(query, pos, rad, vel, dvel);

    query.params = params;
    query.invHorizTime = 1.0 / query.params.horizTime;
    query.vmax = vmax;
    query.invVmax = vmax > 0 ? 1.0 / vmax : MAX_VALUE;

    // build sampling pattern aligned to desired velocity
    std::array<float, PATTERN_SIZE>& pat = query.pattern;

    const double ndivs = js::max(1, js::min(query.params.adaptiveDivs, DT_MAX_PATTERN_DIVS));
    const double nrings = js::max(1, js::min(query.params.adaptiveRings, DT_MAX_PATTERN_RINGS));
    const double depth = query.params.adaptiveDepth;

    const double da = (1.0 / ndivs) * DT_PI * 2;
    if (query.patternTrigDivs != ndivs) {
        query.patternTrigDivs = ndivs;
        query.patternCos = js::cos(da);
        query.patternSin = js::sin(da);
        query.patternHalfCos = js::cos(da * 0.5);
        query.patternHalfSin = js::sin(da * 0.5);
    }
    const double ca = query.patternCos;
    const double sa = query.patternSin;

    // desired direction
    Vec3 ddir = dvel;
    normalize2D(ddir);

    // rotated by da/2
    Vec3 ddir2;
    ddir2[0] = ddir[0] * query.patternHalfCos - ddir[2] * query.patternHalfSin;
    ddir2[2] = ddir[0] * query.patternHalfSin + ddir[2] * query.patternHalfCos;
    ddir2[1] = ddir[1];

    int npat = query.patternCount;
    const bool patternReusable = query.patternDivs == ndivs && query.patternRings == nrings && query.patternDepth == depth &&
                                 query.patternDirectionX == ddir[0] && query.patternDirectionZ == ddir[2];

    // float stores round to float precision; reads widen back to double
    const auto at = [&pat](int index) -> double { return double(pat[size_t(index)]); };
    const auto store = [&pat](int index, double value) { pat[size_t(index)] = float(value); };

    if (!patternReusable) {
        npat = 0;

        // always add sample at zero
        store(npat * 2, 0);
        store(npat * 2 + 1, 0);
        npat++;

        for (int j = 0; j < nrings; ++j) {
            const double r = (nrings - j) / nrings;
            // use pattern similar to C++: ddir[(j%2)*3] selects between ddir and ddir2
            const Vec3& baseDir = j % 2 == 0 ? ddir : ddir2;

            store(npat * 2, baseDir[0] * r);
            store(npat * 2 + 1, baseDir[2] * r);
            int last1 = npat;  // Point to the current sample index.
            int last2 = last1; // Both point to the same location initially.
            npat++;

            for (int i = 1; i < ndivs - 1; i += 2) {
                // Get next point on the "right" (rotate CW)
                store(npat * 2, at(last1 * 2) * ca + at(last1 * 2 + 1) * sa);
                store(npat * 2 + 1, -at(last1 * 2) * sa + at(last1 * 2 + 1) * ca);

                // Get next point on the "left" (rotate CCW)
                store(npat * 2 + 2, at(last2 * 2) * ca - at(last2 * 2 + 1) * sa);
                store(npat * 2 + 3, at(last2 * 2) * sa + at(last2 * 2 + 1) * ca);

                last1 = npat;     // Point to current "right" element.
                last2 = npat + 1; // Point to current "left" element.
                npat += 2;
            }

            if ((js::toInt32(ndivs) & 1) == 0) {
                store(npat * 2, at(last2 * 2) * ca - at(last2 * 2 + 1) * sa);
                store(npat * 2 + 1, at(last2 * 2) * sa + at(last2 * 2 + 1) * ca);
                npat++;
            }
        }

        query.patternCount = npat;
        query.patternDirectionX = ddir[0];
        query.patternDirectionZ = ddir[2];
        query.patternDivs = ndivs;
        query.patternRings = nrings;
        query.patternDepth = depth;
    }

    // start sampling
    double cr = vmax * (1.0 - query.params.velBias);
    Vec3 res;
    res[0] = dvel[0] * query.params.velBias;
    res[1] = 0;
    res[2] = dvel[2] * query.params.velBias;

    int ns = 0;

    // pre-compute vmax squared for bounds checking
    const double vmaxPlusEpsilon = vmax + 0.001;
    const double vmaxSqr = vmaxPlusEpsilon * vmaxPlusEpsilon;

    // best penalty of the previous level, MAX_VALUE when it found no sample
    double previousPenalty = MAX_VALUE;

    for (int k = 0; k < depth; ++k) {
        double minPenalty = MAX_VALUE;
        double bvelX = 0;
        double bvelZ = 0;

        const double resX = res[0];
        const double resZ = res[2];

        // pattern[0] is the zero offset: after the first level that sample is the
        // previous best, and scoring it again gives the same penalty
        int first = 0;
        if (k > 0 && npat > 0 && previousPenalty < MAX_VALUE) {
            minPenalty = previousPenalty;
            bvelX = resX + at(0) * cr;
            bvelZ = resZ + at(1) * cr;
            ns++;
            first = 1;
        }

        for (int i = first; i < npat; ++i) {
            const double vcandX = resX + at(i * 2) * cr;
            const double vcandZ = resZ + at(i * 2 + 1) * cr;

            if (vcandX * vcandX + vcandZ * vcandZ > vmaxSqr) {
                continue;
            }

            const double penalty = processSample(query, vcandX, vcandZ, vel[0], vel[2], dvel[0], dvel[2], minPenalty);
            ns++;

            if (penalty < minPenalty) {
                minPenalty = penalty;
                bvelX = vcandX;
                bvelZ = vcandZ;
            }
        }

        res[0] = bvelX;
        res[1] = 0;
        res[2] = bvelZ;
        previousPenalty = minPenalty;
        cr *= 0.5;
    }

    outVelocity = res;
    return ns;
}

} // namespace navcat::obstacle_avoidance
