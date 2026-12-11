#include "droneManager.hpp"

#include "FileExplorer/include/file_dialogue.hpp"

#include "imgui/imgui.h"

void incrementString(char *str, std::size_t len);

DroneManager::DroneManager(NRA::VGL::VertexBufferLayout &layout):
mainDrone{nullptr},
mainDroneInit{nullptr},
layout(layout){
    this->droneInit.push_back(new Drone::droneInit());
    std::filesystem::path basicQuadPath = this->dronePath / "basic_quad";
    this->droneInit.push_back(new Drone::droneInit(basicQuadPath));
}

DroneManager::~DroneManager(){
    for(int i=0;i<this->drones.size();++i){
        delete this->drones.at(i);
    }
    for(int i=0;i<this->droneInit.size();++i){
        delete this->droneInit.at(i);
    }
}

void DroneManager::droneMenu(NRA::VGL::Camera_T<NRA::VGL::SpacialTree> &camera){
    static const std::size_t newDroneNameSize = 32;
    static char newDroneName[newDroneNameSize] = {"Drone 0\0"};

    //ImGui::WindowHint
    ImGui::Begin("Drones");
    
    ImGui::BeginChild("droneList");
    ImGui::InputText("Drone name", newDroneName, newDroneNameSize);
    if(ImGui::Button("+##Add drone")){
        Drone *drone;
        if(this->mainDroneInit != nullptr){
            drone = new Drone(newDroneName, layout, *this->mainDroneInit);
        }else{
            std::vector<Drone::thruster> thrusters{ // FL, FR, BR, BL
                {0.0f,5.0f,1.14777f,1.14e-6,10000.0, 1.0,0.0,{{-0.16f,0.1f,0.16f},glm::quat(glm::vec3(0,0,0))}},
                {0.0f,5.0f,1.14777f,1.14e-6,10000.0,-1.0,0.0,{{0.16f,0.1f,0.16f},glm::quat(glm::vec3(0,0,0))}},
                {0.0f,5.0f,1.14777f,1.14e-6,10000.0, 1.0,0.0,{{0.16f,0.1f,-0.16f},glm::quat(glm::vec3(0,0,0))}},
                {0.0f,5.0f,1.14777f,1.14e-6,10000.0,-1.0,0.0,{{-0.16f,0.1f,-0.16f},glm::quat(glm::vec3(0,0,0))}}
            };
            drone = new Drone(newDroneName, layout, {}, thrusters);
        }
        drone->controller = new QuadController();
        this->drones.push_back(drone);

        incrementString(newDroneName, newDroneNameSize);
    }
    for(std::size_t i=0;i<drones.size();){
        Drone *d = drones.at(i);
        bool del = false, focus = false;
        d->renderUI(i, del, focus, d == mainDrone);
        if(del){
            if(d == mainDrone){
                NRA::VGL::SpacialTree &cameraSpacial = camera.getSpacial();
                cameraSpacial.changeParent(nullptr);
                mainDrone = nullptr;
            }
            delete d;
            drones.erase(drones.begin() + i);
        }else{
            if(focus){
                mainDrone = d;
                NRA::VGL::SpacialTree &cameraSpacial = camera.getSpacial();
                cameraSpacial.changeParent(d->getSpacial());
            }
            ++i;
        }
    }
    ImGui::EndChild();
    //ImGui::SameLine();
    ImGui::BeginChild("droneInitList");
    for(std::size_t i=0;i<this->droneInit.size();++i){
        Drone::droneInit *d = droneInit.at(i);
        bool del = false, focus = false;
        d->renderUI(i, del, focus, d == mainDroneInit);
        if(del){
            if(d == mainDroneInit){
                mainDroneInit = nullptr;
            }
            delete d;
            droneInit.erase(droneInit.begin() + i);
        }else{
            if(focus){
                mainDroneInit = d;
            }
            ++i;
        }
    }
    ImGui::EndChild();
    ImGui::End();
    if(this->mainDrone != nullptr){
        this->mainDrone->renderFocus(true);
    }
}
void DroneManager::update(double dt){
    for(Drone *d : this->drones){
        if(d->controller != nullptr){
            d->updateController();
        }
        d->update(dt);
    }
}

void DroneManager::render(NRA::VGL::Shader &shader){
    for(Drone *d : drones){
        d->updateController();
        d->render(shader);
    }
}

void incrementString(char *str, std::size_t len){
    std::size_t nameLen = strnlen(str, len);
    if(0<nameLen && nameLen<len){
        std::size_t i=nameLen-1;
        bool incremented = false;
        if('0' <= str[i] && str[i] <= '9'){
            std::size_t j = i;
            while(0<j && '0' <= str[j] && str[j] <= '9'){
                if(str[j] < '9'){
                    ++str[j];
                    incremented = true;
                    break;
                }else{
                    str[j] = '0';
                }
                --j;
            }
            if(!incremented){
                if(nameLen < len-1){
                    str[++j] = '1';
                    while(j<=i){
                        str[++j] = '0';
                    }
                }else{
                    while(j<i){
                        str[++j] = '0';
                    }
                }
            }
        }
    }
}