#include "Scene2.h"
#include <glm/gtx/quaternion.hpp>
#include <imgui.h>
#include "glm/gtx/string_cast.hpp"

namespace {
    void printBox(const RigidbodyBox& box){
        std::cout << "position: " << glm::to_string(box.center_mass) << std::endl;
        std::cout << "linear velocity: " << glm::to_string(box.linear_velocity) << std::endl;
        std::cout << "angular velocity: " << glm::to_string(box.angular_velocity) << std::endl;
        std::cout << "angular momentum: " << glm::to_string(box.angular_momentum) << std::endl;
        std::cout << "orientation: " << glm::to_string(box.orientation) << std::endl;
    }

    float dt = 0.01f;
    glm::vec3 p_push(0.3f, 0.5f, 0.25f);
}

void Scene2::init(){
    box.center_mass = glm::vec3(0.f);
    box.scale = glm::vec3(1.f, 0.6f, 0.5);
    box.mass = 2.f;
    box.orientation = glm::angleAxis(
        glm::radians(90.f), glm::vec3(0.f,0.f,1.f)
    );
    box.linear_velocity = glm::vec3(0.f);
    box.angular_velocity = glm::vec3(0.f);
    box.angular_momentum = glm::vec3(0.f);

    box.inverse_intertia = calc_inverse_inertia_body(box.mass, box.scale);
}

void Scene2::eulerStep(float dt, glm::vec3 force_world, glm::vec3 torque_world){
    glm::vec3 r = p_push - box.center_mass;
    //tau = r x F
    glm::vec3 torque = glm::cross(r, force_world);

    glm::quat omega_quaternion(0.f, box.angular_velocity);
    glm::quat omega_d = (omega_quaternion * box.orientation) * 0.5f;
    box.orientation = glm::normalize(box.orientation + omega_d * dt); //IMPORTANT

    //L_1
    box.angular_momentum += torque * dt;
    //omega_1 I_world^-1 L_1
    box.angular_velocity = calc_inverse_inertia_world(box) * box.angular_momentum;


    box.center_mass += dt * box.linear_velocity;
    box.linear_velocity += dt * (force_world / box.mass);
}

glm::mat3 Scene2::calc_inverse_inertia_body(float mass, const glm::vec3 &scale)
{
    const float a = scale.x;
    const float b = scale.y;
    const float c = scale.z;

    const float Ixx = (mass / 12.f) * (b*b + c*c);
    const float Iyy = (mass / 12.f) * (a*a + c*c);
    const float Izz = (mass / 12.f) * (a*a + b*b);
    glm::mat3 inverse_inertia(0.f);
    inverse_inertia[0][0] = 1.f/Ixx;
    inverse_inertia[1][1] = 1.f/Iyy;
    inverse_inertia[2][2] = 1.f/Izz;
    return inverse_inertia;
}

glm::mat3 Scene2::calc_inverse_inertia_world(RigidbodyBox &box)
{
    //R(I_0^-1)R^T
    glm::mat3 R = glm::mat3_cast(box.orientation);
    return R * box.inverse_intertia * glm::transpose(R);
}

glm::vec3 Scene2::get_world_point(const RigidbodyBox &box, const glm::vec3 &point_local)
{
    return (box.orientation * point_local) + box.center_mass;
}

glm::vec3 Scene2::get_point_velocity_world(const RigidbodyBox &box, glm::vec3 &point_world)
{
    glm::vec3 r = point_world - box.center_mass;
    return box.linear_velocity + glm::cross(box.angular_velocity, r);
}

void Scene2::onDraw(Renderer &renderer){
    renderer.drawCube(box.center_mass, box.orientation, box.scale);
}

void Scene2::simulateStep(){
    glm::vec3 force_world(1.f, 1.f, 0.f);
    const glm::vec3 r = p_push - box.center_mass;
    const glm::vec3 torque_world = glm::cross(r, force_world);
    if (ImGui::IsKeyDown(ImGuiKey_Space)) {
        force_world.z += 10.f;
    }
    eulerStep(dt, force_world, torque_world);
}

void Scene2::onGUI(){
    ImGui::SliderFloat("Delta t", &dt, 0.0001f, 0.02f);
}