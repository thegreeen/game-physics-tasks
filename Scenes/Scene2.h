#include "Scene.h"
#include "Types.h"

class Scene2 : public Scene
{
    virtual void onDraw(Renderer &renderer) override;
    virtual void simulateStep() override;
    virtual void onGUI() override;
    virtual void init() override;

    void eulerStep(float dt, glm::vec3 force_world, glm::vec3 torque_world);

    RigidbodyBox box;

    glm::mat3 calc_inverse_inertia_body(float mass, const glm::vec3 &scale);
    glm::mat3 calc_inverse_inertia_world(RigidbodyBox &box);
    glm::vec3 get_world_point(const RigidbodyBox &box, const glm::vec3 &point_local);
    glm::vec3 get_point_velocity_world(const RigidbodyBox &box, glm::vec3 &point_world);

};
