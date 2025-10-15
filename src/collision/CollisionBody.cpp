#include "collision/CollisionBody.hpp"
#include <stdexcept>


CollisionBody::CollisionBody(
    int id,
    std::weak_ptr<Vec2> position,
    bool is_static
) : _id(id), _position(position), _is_static(is_static) {}

bool CollisionBody::operator==(
    const CollisionBody& other
) {
    return this->get_id() == other.get_id();
}

Vec2 CollisionBody::get_closest_point(
    const CollisionBody& body
) const {
    if (std::shared_ptr<Vec2> position = this->_position.lock()) {
        return *position;
    }

    throw std::runtime_error(
        "CollisionBody's position no longer exists."
    );
}

void CollisionBody::move(
    Vec2 value,
    Vec2 collision_point
) {
    if (std::shared_ptr<Vec2> position = this->_position.lock()) {
        position->add(value);
    }
}

int CollisionBody::get_id() const {
    return this->_id;
}

Vec2 CollisionBody::get_position() const {
    if (std::shared_ptr<Vec2> position = this->_position.lock()) {
        return *position;
    }

    throw std::runtime_error(
        "CollisionBody's position no longer exists."
    );
}

float CollisionBody::get_radius() const {
    return this->__radius;
}

bool CollisionBody::is_static() const {
    return this->_is_static;
}
