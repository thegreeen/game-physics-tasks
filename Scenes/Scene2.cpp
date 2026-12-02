#include "Scene2.h"
#include <glm/gtx/quaternion.hpp>
#include <imgui.h>
#include "glm/gtx/string_cast.hpp"

namespace {
    void printPoint(const RigidbodyBox &box){
        std::cout << "position: " << glm::to_string(box.center_mass) << std::endl;
        std::cout << "velocity: " << glm::to_string(box.linear_velocity) << std::endl;
    }
}

void Scene2::init(){
    
}

void Scene2::eulerStep(float dt){
    
}

void Scene2::onDraw(Renderer &renderer){
    
}

void Scene2::simulateStep(){
    
}

void Scene2::onGUI(){
    //ImGui::SliderFloat("Delta t", &dt, 0.0001f, 0.02f);
}