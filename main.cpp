#include <string>
#include <iostream>
#include <chrono>
#include <vector>

#include "imgui/imgui.h"
#include "imgui/backends/imgui_impl_glfw.h"
#include "imgui/backends/imgui_impl_opengl3.h"

#include "NRA_visionGL/config.h"
#include "NRA_visionGL/window.h"
#include "NRA_visionGL/shader.h"
#include "NRA_visionGL/renderable.h"
#include "NRA_visionGL/mesh.h"
#include "NRA_visionGL/meshbuilder.h"
#include "NRA_visionGL/controls.h"
#include "NRA_visionGL/camera.h"
#include "NRA_visionGL/spacial.h"
#include "NRA_visionGL/texture.h"
#include "NRA_visionGL/frameBufferObject.h"

#include "droneManager.hpp"
#include "ground.hpp"

#include "controlBindInit.hpp"

int main(){
    std::cout << "NRA_visionGL test v" << (std::string)NRA_visionGL_VERSION << std::endl;

    NRA::VGL::Window::init();

    std::vector<NRA::VGL::ControlsInit> controlsList;
    getControlList(controlsList);

    NRA::VGL::Controls controls{controlsList};
    NRA::VGL::Window window(800,800,"NRA vision GL test",controls);

    window.makeCurrent();
    window.swapInterval(1);
    Controller::QueryControllers();
    glfwSetJoystickCallback(Controller::joystickCallback);

    glEnable(GL_DEPTH_TEST);
    glEnable(GL_BLEND);
    glBlendFunc(GL_SRC_ALPHA, GL_ONE_MINUS_SRC_ALPHA);
    glEnable(GL_CULL_FACE);
    glCullFace(GL_FRONT);
    glClearColor(0.0f, 0.5f, 0.8f, 1.0f);

    ImGui::CreateContext();
    ImGuiIO &io = ImGui::GetIO();
    io.ConfigFlags |= ImGuiConfigFlags_NavEnableKeyboard;
    ImGui_ImplGlfw_InitForOpenGL(window, true);
    ImGui_ImplOpenGL3_Init();

    std::filesystem::path shaderPath = std::filesystem::current_path().append("res/shaders/");
    std::filesystem::path vertexPath = shaderPath/"shaded_texture"/"shaded_texture.vertex";
    std::filesystem::path fragmentPath = shaderPath/"shaded_texture"/"shaded_texture.fragment";

    NRA::VGL::Shader shader(vertexPath,fragmentPath);

    std::filesystem::path groundShaderPath = std::filesystem::current_path().append("res/shaders/");
    std::filesystem::path groundVertexPath = shaderPath/"ground"/"ground.vertex";
    std::filesystem::path groundFragmentPath = shaderPath/"ground"/"ground.fragment";

    NRA::VGL::Shader groundShader(groundVertexPath,groundFragmentPath);

    NRA::VGL::VertexBufferLayout layout;

    layout.push(GL_FLOAT,3);
    layout.push(GL_FLOAT,2);
    layout.push(GL_FLOAT,3);

    
    NRA::VGL::ProjectionParams projectionParams = {window.getAspect(), NRA::VGL::ProjectionParams::horizontalFOV(90.0f,window.getAspect())};
    NRA::VGL::Camera_T<NRA::VGL::SpacialTree> droneCamera({0.0f,0.0f,10.0f},glm::quat(glm::vec3(0.0f,0.0f,0.0f)),projectionParams,(NRA::VGL::SpacialTree*)nullptr);
    //camera.rotLock = true;
    
    glm::mat4 vpMat;
    glm::vec3 lightPos[2]{
        {0.0f,0.0,0.0f},
        {0.0f,0.0,0.0f}
    };
    float lightCol[2][4]{
        {1.0f, 0.95f, 0.85f, 2.0e8f},
        {0.85f, 0.95f, 1.0f, 5.0e4f}
    };
    
    controls.setSensitivity(0.01);
    
    std::filesystem::path imageDir = std::filesystem::current_path() / "res" / "textures" / "test.png";
    NRA::VGL::Image worldImage(imageDir);
    NRA::VGL::Texture worldTexture(worldImage, {{GL_TEXTURE_MIN_FILTER, GL_NEAREST},{GL_TEXTURE_MAG_FILTER, GL_NEAREST},{GL_TEXTURE_WRAP_S, GL_REPEAT},{GL_TEXTURE_WRAP_T, GL_REPEAT}});

    Ground::Config groundConfig;
    // groundConfig.originY = -1.0;
    groundConfig.bpc = 50;
    groundConfig.chunkCount = 16;
    groundConfig.chunkSize = 10;
    groundConfig.textureScale = 50.0;
    groundConfig.textureOffsetX = -5.0;
    groundConfig.textureOffsetY = -5.0;

    FBN_params noiseParams0;
    noiseParams0.amplitude = 8.0;
    noiseParams0.scale = 0.01;
    noiseParams0.levels = 6;
    noiseParams0.dAmp = 0.5;
    noiseParams0.dScale = 2.0;
    FBN_params noiseParams1;
    noiseParams1.amplitude = 1.0;
    noiseParams1.scale = 0.01;
    noiseParams1.levels = 1;
    noiseParams1.dAmp = 0.5;
    noiseParams1.dScale = 2.0;
    FBN_params noiseParams2;
    noiseParams2.amplitude = 1.0;
    noiseParams2.scale = 0.1;
    noiseParams2.levels = 4;
    noiseParams2.dAmp = 0.5;
    noiseParams2.dScale = 2.0;
    FBN_params noiseParams3;
    noiseParams3.amplitude = 2.0;
    noiseParams3.scale = 0.02;
    noiseParams3.levels = 1;
    noiseParams3.dAmp = 0.5;
    noiseParams3.dScale = 2.0;
    FBN_params noiseParams4;
    noiseParams4.amplitude = 1.0;
    noiseParams4.scale = 0.1;
    noiseParams4.levels = 3;
    noiseParams4.dAmp = 0.5;
    noiseParams4.dScale = 2.0;

    groundConfig.noiseParams = {noiseParams0, noiseParams1, noiseParams2, noiseParams3, noiseParams4};

    Ground ground(layout, groundConfig);
    DroneManager droneManager(layout);

    double totalTime = 0.0;
    auto previousTime = std::chrono::high_resolution_clock::now();
    double yaw = 0.0, pitch = 0.0;
    double sensitivity = 1.0;
    double minPitch = -1.5, maxPitch = 1.5;
    double radius = 10.0;

    while(!(window.shouldClose())){
        auto currentTime = std::chrono::high_resolution_clock::now();
        auto elapsed = currentTime - previousTime;
        previousTime = currentTime;
        double dt = elapsed.count() / 1000000000.0;
        totalTime += dt;

        double theta = 0.01*currentTime.time_since_epoch().count()/180.0e6*std::acos(-1);
        lightPos[0] = {1.0e4*std::sin(theta), 1.0e4, 1.0e4*std::cos(theta)};
        lightPos[1] = {-2.0e2*std::sin(theta), 2.0e2, -2.0e2*std::cos(theta)};

        droneManager.update(dt);

        window.reset();
        NRA::VGL::Window::update();
        
        ImGui_ImplOpenGL3_NewFrame();
        ImGui_ImplGlfw_NewFrame();
        ImGui::NewFrame();

        droneManager.droneMenu(droneCamera);

        if(controls.queryControl(TestControls::pause)){
            if(window.getIsPointerLocked()){
                window.unlockPointer();
            }else{
                window.lockPointer();
            }
            controls.unsetControl(TestControls::pause);
        }
        if (window.getIsPointerLocked() || controls.queryControl(TestControls::rotate)){
            NRA::VGL::SpacialTree &camSpacial = droneCamera.getSpacial();
            auto deltaMousePos = controls.getDMousePos();
            pitch = std::min(std::max(minPitch,pitch + deltaMousePos.second*sensitivity),maxPitch);
            yaw -= deltaMousePos.first*sensitivity;
            if(yaw > 2.0*std::acos(-1)){
                yaw -= 2.0*std::acos(-1);
            }
            if(yaw < -2.0*std::acos(-1)){
                yaw += 2.0*std::acos(-1);
            }
            double sinp = std::sin(pitch);
            double cosp = std::cos(pitch);
            double siny = std::sin(yaw);
            double cosy = std::cos(yaw);
            camSpacial.pos = (float)radius*glm::vec3(siny*cosp,-sinp,cosy*cosp);
            camSpacial.rot = glm::angleAxis((float)yaw, glm::vec3(0.0f,1.0f,0.0f)) * glm::angleAxis((float)pitch, glm::vec3(1.0f,0.0f,0.0f));
        }
        {
            NRA::VGL::SpacialTree &camSpacial = droneCamera.getSpacial();
            auto deltaMouseScroll = controls.getDMouseScroll();;
            radius = std::max(1.0,radius-deltaMouseScroll.second*2.0);

            double sinp = std::sin(pitch);
            double cosp = std::cos(pitch);
            double siny = std::sin(yaw);
            double cosy = std::cos(yaw);
            camSpacial.pos = (float)radius*glm::vec3(siny*cosp,-sinp,cosy*cosp);
            camSpacial.rot = glm::angleAxis((float)yaw, glm::vec3(0.0f,1.0f,0.0f)) * glm::angleAxis((float)pitch, glm::vec3(1.0f,0.0f,0.0f));
        }
        
        
        if(window.getAspectChanged()){
            projectionParams.aspect = window.getAspect();
            droneCamera.updateProjectionMatrix(projectionParams);
        }
        glViewport(0,0,window.getWidth(),window.getHeight());
        glClearColor(0.0f, 0.5f, 0.8f, 1.0f);
        glClear(GL_COLOR_BUFFER_BIT | GL_DEPTH_BUFFER_BIT);

        vpMat = glm::mat4(1.0f);
        droneCamera.transformP(vpMat);

        // Render world
        worldTexture.bind(0);
        shader.bind();
        shader.setUniformMat<4>("U_vpMat", &vpMat[0][0]);

        shader.setUniform3v<float>("u_lightPos",&lightPos[0][0],2);
        shader.setUniform4v<float>("u_lightColor",&lightCol[0][0],2);
        droneManager.render(shader);

        groundShader.bind();
        groundShader.setUniformMat<4>("U_vpMat", &vpMat[0][0]);

        groundShader.setUniform3v<float>("u_lightPos",&lightPos[0][0],2);
        groundShader.setUniform4v<float>("u_lightColor",&lightCol[0][0],2);
        ground.render(groundShader);

        ImGui::Render();
        ImGui_ImplOpenGL3_RenderDrawData(ImGui::GetDrawData());

        window.swapBuffer();
    }

    ImGui_ImplOpenGL3_Shutdown();
    ImGui_ImplGlfw_Shutdown();
    ImGui::DestroyContext();
}