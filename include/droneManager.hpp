#pragma once

#include <vector>
#include <filesystem>

#include "NRA_visionGL/camera.h"

#include "drone.hpp"

class DroneManager{
public:
    std::filesystem::path dronePath = std::filesystem::current_path() / "res" / "drones";
private:
    std::vector<Drone*> drones;
    Drone *mainDrone;
    std::vector<Drone::droneInit*> droneInit;
    Drone::droneInit *mainDroneInit;
    NRA::VGL::VertexBufferLayout &layout;
public:
    DroneManager(NRA::VGL::VertexBufferLayout &layout);
    ~DroneManager();
    void droneMenu(NRA::VGL::Camera_T<NRA::VGL::SpacialTree> &camera);
    void update(double dt);
    void render(NRA::VGL::Shader &shader);
    void loadDroneFolder(std::filesystem::path &folderPath);
};