#include "Scene.h"
#include "Types.h"

class Scene1 : public Scene
{
    virtual void onDraw(Renderer &renderer) override;
    virtual void simulateStep() override;
    virtual void onGUI() override;
    virtual void init() override;

    void eulerStep(float dt);

    RigidbodyBox box;

    glm::mat3 calc_inverse_inertia_body(float mass, const glm::vec3 &scale);
    glm::mat3 calc_inverse_inertia_world(RigidbodyBox &box);
};