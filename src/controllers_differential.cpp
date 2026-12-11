#include "controllers/differential.hpp"

#include <iostream>

double applyRate(float input, double exp, double sup, double range){
    double i = input;
    double e = (1.0+exp*(i*i-1.0))*i;
    double s = e*(1.0+std::abs(i)*sup);
    return range * s;
};

void controller::differential_manual(std::array<double, 4>  &res, const std::array<float, 4UL> &commands, double maxAcc){
    maxAcc -= 9.81;
    res.at(0) = applyRate(commands.at(0),0.1,0.05,maxAcc);
    res.at(1) = applyRate(commands.at(1),0.1,0.05,maxAcc);
    res.at(2) = applyRate(commands.at(2),0.1,0.05,maxAcc)*0.1;
    res.at(3) = applyRate(commands.at(3),0.1,0.05,maxAcc)*0.1;
}

void controller::differential_guided(std::array<double, 4>  &res, glm::dvec3 pos, glm::dvec3 vel, glm::dvec3 rotAA, glm::dvec3 rotVel){
    // std::array<double, 10> error = {
    //     rotAA.x, rotAA.z, rotVel.x, rotVel.z, pos.x, pos.y, pos.z, vel.x, vel.y, vel.z
    // };
    // std::array<std::array<double, 10>, 3> k = {{
        
    // }};
    // for(int i=0;i<4;++i){
    //     double r = 0.0;
    //     for(int j=0;j<10;++j){
    //         r -= error[j]*k[i][j];
    //     }
    //     res[i] = r;
    // }

}