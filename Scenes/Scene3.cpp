#include "Scene3.h"
#include <glm/gtx/quaternion.hpp>
#include <imgui.h>
#include "glm/gtx/string_cast.hpp"

namespace {
    void printPoint(const RigidbodyBox &box){
        std::cout << "position: " << glm::to_string(box.center_mass) << std::endl;
        std::cout << "velocity: " << glm::to_string(box.linear_velocity) << std::endl;
    }
}

void Scene3::init(){
    
}

void Scene3::eulerStep(float dt){
    
}

void Scene3::onDraw(Renderer &renderer){
    
}

void Scene3::simulateStep(){
    
}

void Scene3::onGUI(){
    //ImGui::SliderFloat("Delta t", &dt, 0.0001f, 0.02f);
}