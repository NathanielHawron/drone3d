#include "controller.hpp"
#include "controllers/differential.hpp"

#include <iostream>
#include "imgui/imgui.h"

const std::array<std::string, 13> Controller::MODE_STR = {
    "DEBUG",
    "MANUAL",
    "ACRO",
    "HORIZON",
    "STABILIZE",
    "ALT_HOLD",
    "POS_HOLD",
    "LOITER",
    "WAYPOINT",
    "GUIDED",
    "CIRCLE",
    "LAND",
    "RTH"
};
int Controller::joysticks[16] = {};
void Controller::joystickCallback(int jid, int event){
    if(event == GLFW_CONNECTED){
        Controller::joysticks[jid] = jid;;
    }else if(event == GLFW_DISCONNECTED){
        Controller::joysticks[jid] = -1;
    }
}
void Controller::QueryControllers(){
    for(int jid = GLFW_JOYSTICK_1; jid <= GLFW_JOYSTICK_16; ++jid){
        if(glfwJoystickPresent(jid)){
            Controller::joysticks[jid] = jid;
        }else{
            Controller::joysticks[jid] = -1;
        }
    }
}

Controller::Controller(int mode):
currentMode(mode),
commands{0.0,0.0,0.0,0.0}{

}

void Controller::updateEKF(){
    double accFactor = (imu.accRange/INT16_MAX)*9.81;
    glm::dvec3 acc = {
        this->imu.accx*accFactor,
        this->imu.accy*accFactor,
        this->imu.accz*accFactor
    };
}


QuadController::QuadController(int mode):
Controller(this->isModeSupported(mode) ? mode : MODE_MANUAL){
    this->lastControl = {0.0,0.0,0.0,0.0};
}
QuadController::~QuadController(){

}
bool QuadController::isModeSupported(int mode){
    const int SUPPORTED_MODES = MODE_BIT_DEBUG | MODE_BIT_MANUAL | MODE_ALT_HOLD | MODE_BIT_GUIDED;
    return SUPPORTED_MODES & (1 << mode);
}
std::array<double, 4> QuadController::control(double maxAcc){
    if(this->joystick != -1){
        if(Controller::joysticks[this->joystick] == -1){
            this->joystick = -1;
        }else{
            int count;
            const float deadZone = 0.005;
            const float *axes = glfwGetJoystickAxes(Controller::joysticks[this->joystick], &count);
            if(count >= 4){
                if(std::abs(axes[1]) < deadZone){
                    this->commands.at(0) = 0;
                }else{
                    this->commands.at(0) = -axes[1];
                }
                if(std::abs(axes[0]) < deadZone){
                    this->commands.at(1) = 0;
                }else{
                    this->commands.at(1) = -axes[0];
                }
                if(std::abs(axes[3]) < deadZone){
                    this->commands.at(2) = 0;
                }else{
                    this->commands.at(2) = -axes[3];
                }
                if(std::abs(axes[2]) < deadZone){
                    this->commands.at(3) = 0;
                }else{
                    this->commands.at(3) = axes[2];
                }
            }
        }
    }
    // Calculate error vectors
    // World space position
    glm::dvec3 ePos = this->s.pos-this->goal.pos;
    // World space velocity
    glm::dvec3 eVel = this->s.vel-this->goal.vel;
    // World space acceleration
    glm::dvec3 eAcc = this->s.acc-this->goal.acc;
    // World space rotation (quaternion)
    glm::dquat eRotQ = glm::inverse(this->s.rot)*this->goal.rot;
    if(eRotQ.w < 0.0){
        eRotQ = -eRotQ;
    }
    // World space rotation (euler)
    glm::dvec3 eRotE = glm::eulerAngles(eRotQ);
    double eRotQMag = 2*std::acos(glm::clamp(eRotQ.w,-1.0,1.0));
    glm::dvec3 eRotAA = glm::dvec3{eRotQ.x,eRotQ.y,eRotQ.z} * eRotQMag / std::sqrt(1.0-eRotQ.w*eRotQ.w);
    // Local space angular velocity
    glm::dvec3 eRotVel = this->s.rotVel-this->goal.rotVel;
    // World space heading
    double yaw = glm::yaw(this->s.rot);
    double sYaw = std::sin(yaw);
    double cYaw = std::cos(yaw);
    // Yaw space velocity
    glm::dvec3 eVelL = {
        cYaw*eVel.x + sYaw*eVel.z,
        eVel.y,
        sYaw*eVel.x - cYaw*eVel.z 
    };
    switch(this->currentMode){
        // In DEBUG mode, this function is skipped, so the powers can be written directly from the UI
        case Controller::MODE_MANUAL:{
            controller::differential_manual(this->lastControl, this->commands, maxAcc);
        }break;
        case Controller::MODE_ACRO:{

        }break;
        case Controller::MODE_HORIZON:{

        }break;
        case Controller::MODE_STABILIZE:{

        }break;
        case Controller::MODE_ALT_HOLD:{

        }break;
        case Controller::MODE_POS_HOLD:{

        }break;
        case Controller::MODE_LOITER:{

        }break;
        case Controller::MODE_WAYPOINT:{

        }break;
        case Controller::MODE_GUIDED:{
            controller::differential_guided(this->lastControl, ePos, eVel, eRotAA, eRotVel);
        }break;
        case Controller::MODE_CIRCLE:{

        }break;
        case Controller::MODE_LAND:{

        }break;
        case Controller::MODE_RTH:{

        }break;
    }

    return this->lastControl;
    // return {0,0,0,0};
}

void QuadController::renderUI(){
    if(ImGui::InputScalarN("Rate Exp (thrust, yaw, pitch, roll): ",ImGuiDataType_Double, this->rateExp.data(), 4)){
        for(int i=0;i<4;++i){
            this->rateExp.at(i) = glm::clamp(this->rateExp.at(i),0.0,1.0);
        }
    }
    if(ImGui::InputScalarN("Rate Sup (thrust, yaw, pitch, roll): ",ImGuiDataType_Double, this->rateSup.data(), 4)){
        for(int i=0;i<4;++i){
            this->rateSup.at(i) = glm::clamp(this->rateSup.at(i),0.0,1.0);
        }
    }
    switch(this->currentMode){
        case Controller::MODE_DEBUG:{
            ImGui::Text("Debug Mode");
            ImGui::Text("No controller (use debug menu)");
        }break;
        case Controller::MODE_MANUAL:{
            ImGui::Text("Manual Mode");
        }break;
        case Controller::MODE_ACRO:{
            ImGui::Text("Acro Mode");
        }break;
        case Controller::MODE_HORIZON:{

        }break;
        case Controller::MODE_STABILIZE:{

        }break;
        case Controller::MODE_ALT_HOLD:{
            ImGui::Text("Alt Hold Mode");
            ImGui::InputScalarN("Altitude (global m)",ImGuiDataType_Double,&this->goal.pos.y,1);
        }break;
        case Controller::MODE_POS_HOLD:{

        }break;
        case Controller::MODE_LOITER:{

        }break;
        case Controller::MODE_WAYPOINT:{

        }break;
        case Controller::MODE_GUIDED:{
            //@TODO: Only expose position and yaw for guided mode
            ImGui::Text("Guided Mode");
            ImGui::InputScalarN("Position (global m)",ImGuiDataType_Double,&this->goal.pos.x,3);
            ImGui::InputScalarN("Velocity (global m/s)",ImGuiDataType_Double,&this->goal.vel.x,3);
            glm::dvec3 rot = glm::eulerAngles(this->goal.rot);
            ImGui::InputScalarN("Pitch Yaw Roll (global rad)",ImGuiDataType_Double,&rot.x,3);
            this->goal.rot = glm::dquat(rot);
            ImGui::InputScalarN("Angular Velocity (local rad/s)",ImGuiDataType_Double,&this->goal.rotVel.x,3);
        }break;
        case Controller::MODE_CIRCLE:{

        }break;
        case Controller::MODE_LAND:{

        }break;
        case Controller::MODE_RTH:{

        }break;
    }
    ImGui::Text("T: %f Yaw: %f Pitch: %f Roll: %f",this->lastControl.at(0),this->lastControl.at(1),this->lastControl.at(2),this->lastControl.at(3));
}
void QuadController::resetGoal(){
    //@TODO: Set goal yaw to s yaw
    this->goal = {};
    this->goal.pos = this->s.pos;
}