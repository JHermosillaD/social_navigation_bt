#pragma once
#include <string>
#include <cmath>
#include <algorithm>

namespace social_nav
{
    struct ZoneParams
    {
        double r1_max = 0.3;
        double r2_max = 0.6;
        double r3_max = 1.0;
        double central_half_angle = M_PI / 6.0;
        double lateral_max_angle = M_PI / 2.0;
    };

    enum class Region
    {
        R_I,
        R_II,
        R_III,
        R_IV,
        R_V,
        NONE
    };

    inline Region regionFromString(const std::string &s)
    {
        if (s == "R_I") return Region::R_I;
        if (s == "R_II") return Region::R_II;
        if (s == "R_III") return Region::R_III;
        if (s == "R_IV") return Region::R_IV;
        if (s == "R_V") return Region::R_V;
        return Region::NONE;
    }

    inline Region classifyPoint(double x, double y, const ZoneParams &p)
    {
        if (x <= 0.0) return Region::NONE;

        const double dist = std::sqrt(x * x + y * y);
        const double angle = std::atan2(y, x);

        if (std::abs(angle) <= p.central_half_angle)
        {
            if (dist <= p.r1_max) return Region::R_I;
            if (dist <= p.r2_max) return Region::R_II;
            if (dist <= p.r3_max) return Region::R_III;
        }
        else if (dist <= p.r3_max)
        {
            if (angle > p.central_half_angle && angle <= p.lateral_max_angle) return Region::R_IV;
            if (angle < -p.central_half_angle && angle >= -p.lateral_max_angle) return Region::R_V;
        }
        return Region::NONE;
    }
}

struct VelocityRamp {
    double vx  = 0.0;
    double wz  = 0.0;

    double vx_slew = 0.04;   // m/s per tick
    double wz_slew = 0.20;   // rad/s per tick

    void reset() { vx = 0.0; wz = 0.0; }

    // Step toward target, return true when both are within tolerance of target
    bool step(double target_vx, double target_wz) {
        vx = _slew(vx, target_vx, vx_slew);
        wz = _slew(wz, target_wz, wz_slew);
        return std::abs(vx - target_vx) < 1e-4 &&
               std::abs(wz - target_wz) < 1e-4;
    }

    // Drain to zero; returns true when settled
    bool drain() { return step(0.0, 0.0); }

private:
    static double _slew(double cur, double tgt, double rate) {
        double diff = tgt - cur;
        return (std::abs(diff) <= rate) ? tgt : cur + std::copysign(rate, diff);
    }
};
