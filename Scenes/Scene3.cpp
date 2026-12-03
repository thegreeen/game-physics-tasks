#include "Scene3.h"
#include <glm/gtx/quaternion.hpp>
#include <imgui.h>
#include "glm/gtx/string_cast.hpp"
#include "util/CollisionDetection.h"

namespace {
    void printBox(const RigidbodyBox& box){
        std::cout << "position: " << glm::to_string(box.center_mass) << std::endl;
        std::cout << "linear velocity: " << glm::to_string(box.linear_velocity) << std::endl;
        std::cout << "angular velocity: " << glm::to_string(box.angular_velocity) << std::endl;
        std::cout << "angular momentum: " << glm::to_string(box.angular_momentum) << std::endl;
        std::cout << "orientation: " << glm::to_string(box.orientation) << std::endl;
    }

    glm::mat4 getWorldFromObj(RigidbodyBox rb)
    {
        glm::mat4 rotationMatrix = glm::mat4_cast(rb.orientation);
        glm::mat4 scaleMatrix = glm::scale(glm::mat4(1), rb.scale);
        glm::mat4 translationMatrix = glm::translate(glm::mat4(1), rb.center_mass);
        return translationMatrix * rotationMatrix * scaleMatrix;
    }

    float dt = 0.01f;
    bool cam_follow_box = false;
}

void Scene3::init(){
    boxes.resize(2);
    int index = 0;
    for(auto& box : boxes){
        box.center_mass = glm::vec3(index * 2, 0.f, index * -0.3f);
        box.scale = glm::vec3(1.f, 0.6f, 0.5);
        box.mass = 2.f;
        box.orientation = glm::angleAxis(
            glm::radians(index * 45.f), glm::vec3(1.f,1.f,1.f)
        );
        box.linear_velocity = glm::vec3(index * -1.f, 0.f, 0.f);
        box.angular_velocity = glm::vec3(0.f);
        box.angular_momentum = glm::vec3(0.f);

        box.inverse_intertia = calc_inverse_inertia_body(box.mass, box.scale);
        index++;
    }
}

void Scene3::eulerStep(float dt, glm::vec3 force_world){
    for(auto& box : boxes){
        //glm::vec3 r = p_push - box.center_mass;
        //tau = r x F
        //glm::vec3 torque = glm::cross(r, force_world);
    
        glm::quat omega_quaternion(0.f, box.angular_velocity);
        glm::quat omega_d = (omega_quaternion * box.orientation) * 0.5f;
        box.orientation = glm::normalize(box.orientation + omega_d * dt); //IMPORTANT

        //L_1 (no need for only collision)
        //box.angular_momentum += torque * dt;
        //w_1 = I_world^-1 L_1
        box.angular_velocity = calc_inverse_inertia_world(box) * box.angular_momentum;

        //pos/vel update
        box.center_mass += dt * box.linear_velocity;
        box.linear_velocity += dt * (force_world / box.mass);
    }
}

glm::mat3 Scene3::calc_inverse_inertia_body(float mass, const glm::vec3 &scale)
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

glm::mat3 Scene3::calc_inverse_inertia_world(RigidbodyBox &box)
{
    //R(I_0^-1)R^T
    glm::mat3 R = glm::mat3_cast(box.orientation);
    return R * box.inverse_intertia * glm::transpose(R);
}

glm::vec3 Scene3::get_world_point(const RigidbodyBox &box, const glm::vec3 &point_local)
{
    return (box.orientation * point_local) + box.center_mass;
}

glm::vec3 Scene3::get_point_velocity_world(const RigidbodyBox &box, glm::vec3 &point_world)
{
    glm::vec3 r = point_world - box.center_mass;
    return box.linear_velocity + glm::cross(box.angular_velocity, r);
}

void Scene3::onDraw(Renderer &renderer){
    for(auto& box : boxes){
        renderer.drawCube(box.center_mass, box.orientation, box.scale);
    }

    //FLoor
    const glm::mat4 world_from_view = glm::inverse(renderer.camera.viewMatrix);
    const glm::vec3 camera_world(world_from_view[3]);

    const float center_x = std::floor(camera_world.x);
    const float center_y = std::floor(camera_world.y);
    const int half_extent = 100;
    const float extent = static_cast<float>(half_extent);

    for (int i = -half_extent; i <= half_extent; ++i) {
        const float x = center_x + static_cast<float>(i);
        const float y = center_y + static_cast<float>(i);
        renderer.drawLine(glm::vec3(x, center_y - extent, -0.5f), glm::vec3(x, center_y + extent, -0.5f), glm::vec4(1));
        renderer.drawLine(glm::vec3(center_x - extent, y, -0.5f), glm::vec3(center_x + extent, y, -0.5f), glm::vec4(1));
    }
}

void Scene3::simulateStep(){
    eulerStep(dt, glm::vec3(0.f));
    //calc obj2world
    auto transform = [](const RigidbodyBox& box){
        return getWorldFromObj(box);
    };
    auto world1 = transform(boxes[0]);
    auto world2 = transform(boxes[1]);

    CollisionInfo hit = collisionTools::checkCollisionSAT(world1, world2);
    if(!hit.isColliding) return;

    auto& one = boxes[0];
    auto& two = boxes[1];
    glm::vec3 hitNormal = glm::normalize(hit.normalWorld);
    glm::vec3 r1 = hit.collisionPointWorld - one.center_mass;
    glm::vec3 r2 = hit.collisionPointWorld - two.center_mass;
    glm::vec3 velocityOne = one.linear_velocity + glm::cross(one.angular_velocity, r1);
    glm::vec3 velocityTwo = two.linear_velocity + glm::cross(two.angular_velocity, r2);
    float speed = glm::dot(velocityOne - velocityTwo, hitNormal);
    if(speed >= 0.f) //moving apart
       { return;}

    //calc J
    float restitution = 1.f;
    glm::mat3 inverseInertia1 = calc_inverse_inertia_world(one);
    glm::mat3 inverseInertia2 = calc_inverse_inertia_world(two);
    float denom = 1.f/one.mass + 1.f / two.mass + glm::dot(hitNormal, (glm::cross(inverseInertia1 * glm::cross(r1, hitNormal), r1) + glm::cross(r2, hitNormal), r2));
    float j = -(1.f + restitution) * speed / denom;
    glm::vec3 impulse = j * hitNormal;

    //apply
    one.linear_velocity = one.linear_velocity + impulse / one.mass;
    two.linear_velocity = two.linear_velocity - impulse / two.mass;
    one.angular_momentum = one.angular_momentum + glm::cross(r1, impulse);
    two.angular_momentum = two.angular_momentum - glm::cross(r2, impulse);

    one.angular_velocity = inverseInertia1 * one.angular_momentum;
    two.angular_velocity = inverseInertia2 * two.angular_momentum;
}

void Scene3::onGUI(){
    ImGui::SliderFloat("Delta t", &dt, 0.0001f, 0.02f);
    ImGui::Checkbox("Follow Box 1", &cam_follow_box);

    if(cam_follow_box){
        glm::vec3 offset(8.0f, -8.0f, 5.0f);
        glm::vec3 target = boxes[0].center_mass;
        Renderer::camera.position = target + offset;
        Renderer::camera.lookAt(target);
    }
}