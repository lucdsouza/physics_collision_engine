#include "collision/CapsuleCollisionBody.hpp"
#include <algorithm>


CapsuleCollisionBody::CapsuleCollisionBody(
    int id,
    std::weak_ptr<Vec2> position,
    std::weak_ptr<Vec2> end_position,
    float radius,
    bool is_static
) : CollisionBody(id, position, is_static) {
    this->_end_position = end_position;
    this->__radius = radius;
}

Vec2 CapsuleCollisionBody::get_closest_point(
    const CollisionBody& body
) const {
    Vec2 position = this->get_position();
    Vec2 capsule_vector = this->get_end_position() - position;
    Vec2 vector_to_body = body.get_position() - position;

    float capsule_vector_squared_mag = capsule_vector.get_dot(capsule_vector);

    if (capsule_vector_squared_mag == 0) {
        return position;    // NOTE: Degenerate case, the
                            // capsule is a circle.
    }

    // NOTE: Clamps the size of the capsule from 0 to 1, so the closest
    // point is created within it, not outside the capsule.
    float t = capsule_vector.get_dot(vector_to_body) / capsule_vector_squared_mag;
    t = std::max(0.0f, std::min(1.0f, t));

    return Vec2(
        position.get_x() + t * capsule_vector.get_x(),
        position.get_y() + t * capsule_vector.get_y()
    );
}

void CapsuleCollisionBody::move(
    Vec2 value,
    Vec2 collision_point
) {
    float distance_from_start = this->get_position()
                                        .get_squared_distance(collision_point);
    float distance_to_end = this->get_end_position()
                                        .get_squared_distance(collision_point);

    // NOTE: Decides which edge of the capsule it should move.
    if (distance_from_start < distance_to_end) {
        CollisionBody::move(value, collision_point);
    
    } else {
        if (
            std::shared_ptr<Vec2> pos = this->_end_position.lock()
        ) {
            pos->add(value);
        }
    }
}

Vec2 CapsuleCollisionBody::get_end_position() const {
    if (
        std::shared_ptr<Vec2> position = this->_end_position.lock()
    ) {
        return *position;
    }

    throw std::runtime_error(
        "CollisionBody's end position no longer exists."
    );
}
