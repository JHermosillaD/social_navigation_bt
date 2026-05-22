#pragma once
#include <string>
#include <cmath>

/**
 *   R_I   : 0  - r1_max
 *   R_II  : r1_max - r2_max
 *   R_III : r2_max - r3_max   (same outer radius as R_IV / R_V)
 *   R_IV  : left lateral cone,  distance <= r3_max
 *   R_V   : right lateral cone, distance <= r3_max
 */
namespace social_nav
{

    struct ZoneParams
    {
        double r1_max = 0.5;
        double r2_max = 1.0;
        double r3_max = 2.5;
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
        if (s == "R_I")
            return Region::R_I;
        if (s == "R_II")
            return Region::R_II;
        if (s == "R_III")
            return Region::R_III;
        if (s == "R_IV")
            return Region::R_IV;
        if (s == "R_V")
            return Region::R_V;
        return Region::NONE;
    }

    inline Region classifyPoint(double x, double y, const ZoneParams &p)
    {
        if (x <= 0.0)
            return Region::NONE;

        const double dist = std::sqrt(x * x + y * y);
        const double angle = std::atan2(y, x);

        if (std::abs(angle) <= p.central_half_angle)
        {
            if (dist <= p.r1_max)
                return Region::R_I;
            if (dist <= p.r2_max)
                return Region::R_II;
            if (dist <= p.r3_max)
                return Region::R_III;
        }
        else if (dist <= p.r3_max)
        {
            if (angle > p.central_half_angle && angle <= p.lateral_max_angle)
                return Region::R_IV;
            if (angle < -p.central_half_angle && angle >= -p.lateral_max_angle)
                return Region::R_V;
        }
        return Region::NONE;
    }
}