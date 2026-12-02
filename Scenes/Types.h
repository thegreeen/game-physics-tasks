#pragma once
#include <glm/glm.hpp>
#include <glm/gtc/quaternion.hpp>

struct RigidbodyBox{
    glm::vec3 center_mass;
    glm::vec3 scale;
    glm::vec3 linear_velocity;
    glm::vec3 angular_velocity;
    float mass;
    glm::quat orientation{1.f, 0.f, 0.f, 0.f}; //q
    glm::vec3 angular_momentum; //L (world)
    glm::mat3 inverse_intertia; //I_0^-1
};