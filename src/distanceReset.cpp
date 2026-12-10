#include "distanceReset.hpp"
#include "pros/rtos.hpp"
#include <algorithm>
#include <cmath>
#include <cstdio>

namespace {
constexpr float DEG = M_PI / 180.0f;
constexpr float CORNER_MARGIN = 8; // inches: ignore beams that land this close to a corner

/**
 * Read a sensor several times and return the median, in inches.
 * Returns -1 if it has no good reading (nothing in range or low confidence).
 */
float readInches(pros::Distance& s) {
    std::vector<float> good;
    for (int i = 0; i < 5; i++) {
        const int mm = s.get_distance();
        const int conf = s.get_confidence();
        // 9999 = nothing seen; confidence only means something past 200 mm
        if (mm != PROS_ERR && mm > 0 && mm < 2500 && (mm < 200 || conf >= 30)) good.push_back(mm / 25.4f);
        pros::delay(15);
    }
    if (good.size() < 3) return -1;
    std::sort(good.begin(), good.end());
    return good[good.size() / 2];
}
} // namespace

DistanceReset::DistanceReset(lemlib::Chassis& chassis, std::initializer_list<DistSensor*> sensors, float startX,
                             float startY, float startHeading)
    : chassis(chassis),
      sensors(sensors),
      startX(startX),
      startY(startY),
      startHeading(startHeading) {}

void DistanceReset::setStartPose(float x, float y, float heading) {
    startX = x;
    startY = y;
    startHeading = heading;
}

void DistanceReset::setFieldHalf(float inches) { fieldHalf = inches; }

void DistanceReset::setMaxCorrection(float inches) { maxCorrection = inches; }

void DistanceReset::setMaxAngle(float degrees) { maxAngle = degrees; }

void DistanceReset::setVerbose(bool on) { verbose = on; }

int DistanceReset::reset() { return resetWith(sensors); }

int DistanceReset::reset(std::initializer_list<DistSensor*> only) { return resetWith(std::vector<DistSensor*>(only)); }

int DistanceReset::resetWith(const std::vector<DistSensor*>& use) {
    chassis.waitUntilDone(); // readings are only trustworthy while the robot is still

    // ---- current pose: code coordinates -> field coordinates
    const lemlib::Pose pose = chassis.getPose();
    const float h0 = startHeading * DEG;
    const float c0 = std::cos(h0), s0 = std::sin(h0);
    const float fx = startX + pose.x * c0 + pose.y * s0;
    const float fy = startY - pose.x * s0 + pose.y * c0;
    const float fh = (pose.theta + startHeading) * DEG; // field heading, clockwise from up
    const float ch = std::cos(fh), sh = std::sin(fh);

    float sumX = 0, sumY = 0;
    int nX = 0, nY = 0;
    const float minDot = std::cos(maxAngle * DEG);

    for (DistSensor* d : use) {
        // where the sensor is on the field, and which way it points
        const float ox = d->xOffset * ch + d->yOffset * sh; // sensor position minus robot centre
        const float oy = -d->xOffset * sh + d->yOffset * ch;
        const float sx = fx + ox, sy = fy + oy;
        const float a = fh + d->facing * DEG;
        const float dx = std::sin(a), dy = std::cos(a);

        // which wall the beam should hit first, and how far away odometry thinks it is
        float expected = 1e9f;
        bool xWall = false;
        float wall = 0;
        if (std::fabs(dx) > 1e-3f) {
            const float w = dx > 0 ? fieldHalf : -fieldHalf;
            const float t = (w - sx) / dx;
            if (t > 0 && t < expected) expected = t, xWall = true, wall = w;
        }
        if (std::fabs(dy) > 1e-3f) {
            const float w = dy > 0 ? fieldHalf : -fieldHalf;
            const float t = (w - sy) / dy;
            if (t > 0 && t < expected) expected = t, xWall = false, wall = w;
        }
        const float dirToWall = std::fabs(xWall ? dx : dy);
        if (expected > 1e8f || dirToWall < minDot) {
            if (verbose) std::printf("[dist reset] port %d: not square to a wall, skipped\n", d->sensor.get_port());
            continue;
        }
        // near a corner the beam could really be hitting the other wall, so don't trust it
        const float along = xWall ? sy + expected * dy : sx + expected * dx;
        if (std::fabs(along) > fieldHalf - CORNER_MARGIN) {
            if (verbose) std::printf("[dist reset] port %d: aimed too close to a corner, skipped\n", d->sensor.get_port());
            continue;
        }

        const float measured = readInches(d->sensor);
        if (measured < 0) {
            if (verbose) std::printf("[dist reset] port %d: no good reading, skipped\n", d->sensor.get_port());
            continue;
        }
        if (std::fabs(measured - expected) > maxCorrection) {
            // probably seeing a field element or another robot instead of the wall
            if (verbose)
                std::printf("[dist reset] port %d: read %.1f in, expected %.1f, too far off, skipped\n",
                            d->sensor.get_port(), measured, expected);
            continue;
        }

        // the true robot-centre coordinate along that wall's axis
        if (xWall) {
            sumX += wall - measured * dx - ox;
            nX++;
        } else {
            sumY += wall - measured * dy - oy;
            nY++;
        }
    }

    if (nX == 0 && nY == 0) return 0;
    const float trueX = nX ? sumX / nX : fx;
    const float trueY = nY ? sumY / nY : fy;

    // ---- field coordinates -> code coordinates (same frame as the auton; no new zero)
    const float ex = trueX - startX, ey = trueY - startY;
    const float codeX = ex * c0 - ey * s0;
    const float codeY = ex * s0 + ey * c0;
    if (verbose)
        std::printf("[dist reset] (%.2f, %.2f) -> (%.2f, %.2f)\n", pose.x, pose.y, codeX, codeY);
    chassis.setPose(codeX, codeY, pose.theta);
    return (nX ? 1 : 0) + (nY ? 1 : 0);
}
