#include "Scene4.h"
#include <glm/gtx/quaternion.hpp>
#include <imgui.h>
#include "glm/gtx/string_cast.hpp"

namespace {
    void printPoint(const RigidbodyBox &box){
        std::cout << "position: " << glm::to_string(box.center_mass) << std::endl;
        std::cout << "velocity: " << glm::to_string(box.linear_velocity) << std::endl;
    }
}

void Scene4::init(){
    
}

void Scene4::eulerStep(float dt){
    
}

void Scene4::onDraw(Renderer &renderer){
    
}

void Scene4::simulateStep(){
    
}

void Scene4::onGUI(){
    //ImGui::SliderFloat("Delta t", &dt, 0.0001f, 0.02f);
}