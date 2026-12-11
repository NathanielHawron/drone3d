#pragma once
#include <array>
#include "glm/glm.hpp"
#include "glm/gtc/quaternion.hpp"

namespace controller{
    void differential_manual(std::array<double, 4>  &res, const std::array<float, 4UL> &commands, double maxAcc);
    void differential_acro(std::array<double, 4>  &res);
    void differential_horizon(std::array<double, 4>  &res);
    void differential_stabilize(std::array<double, 4>  &resl);
    void differential_alt_hold(std::array<double, 4>  &res);
    void differential_pos_hold(std::array<double, 4>  &res);
    void differential_loiter(std::array<double, 4>  &res);
    void differential_waypoint(std::array<double, 4>  &res);
    void differential_guided(std::array<double, 4>  &res, glm::dvec3 pos, glm::dvec3 vel, glm::dvec3 rotAA, glm::dvec3 rotVel);
    void differential_circle(std::array<double, 4>  &res);
    void differential_land(std::array<double, 4>  &res);
    void differential_rth(std::array<double, 4>  &res);
}