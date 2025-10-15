#include "collision/CircleCollisionBody.hpp"


CircleCollisionBody::CircleCollisionBody(
    int id,
    std::weak_ptr<Vec2> position,
    float radius,
    bool is_static
) : CollisionBody(id, position, is_static) {
    this->__radius = radius;
}
