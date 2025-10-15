#include "physics/RigidBody.hpp"
#include <cmath>


RigidBody::RigidBody(
    std::weak_ptr<Vec2> position,
    float mass,
    float bounciness,
    float friction
) : RigidBody(position, {}, mass, bounciness, friction, true, false) {}

RigidBody::RigidBody(
    std::weak_ptr<Vec2> position,
    std::weak_ptr<Vec2> end_position,
    float mass,
    float bounciness,
    float friction
) : RigidBody(
    position, end_position, mass, bounciness, friction, true, false
) {}

RigidBody::RigidBody(
    std::weak_ptr<Vec2> position,
    float mass,
    float bounciness,
    float friction,
    bool uses_gravity,
    bool is_static
) : RigidBody(
    position, {}, mass, bounciness, friction, uses_gravity, is_static
) {}

RigidBody::RigidBody(
    std::weak_ptr<Vec2> position,
    std::weak_ptr<Vec2> end_position,
    float mass,
    float bounciness,
    float friction,
    bool uses_gravity,
    bool is_static
) :
    _position(position),
    _end_position(end_position),
    _mass(mass),
    _bounciness(bounciness),
    _friction(friction),
    _uses_gravity(uses_gravity),
    _is_static(is_static)
{
    if (is_static) {
        this->change_velocity(Vec2(0.0f, 0.0f));
        this->put_to_sleep();
    }
}

void RigidBody::update(float deltatime) {
    if (std::shared_ptr<Vec2> pos = this->_position.lock()) {
        pos->add(this->get_velocity() * deltatime);
    }

    if (std::shared_ptr<Vec2> end_pos = this->_end_position.lock()) {
        end_pos->add(this->get_velocity() * deltatime);
    }
}

void RigidBody::add_force(Vec2 force, float deltatime) {
    Vec2 acceleration = force / this->get_mass();
    this->_velocity.add(acceleration * deltatime);

    this->_is_sleeping = false;
}

void RigidBody::add_acceleration(
    Vec2 acceleration,
    float deltatime
) {
    this->_velocity.add(acceleration * deltatime);

    this->_is_sleeping = false;
}

void RigidBody::add_impulse(float power, float angle) {
    Vec2 unit_vector(std::cos(angle), std::sin(angle));

    this->_velocity.add(unit_vector * power);

    this->_is_sleeping = false;
}

void RigidBody::set_velocity_along_angle(float power, float angle) {
    Vec2 direction(std::cos(angle), std::sin(angle));

    // NOTE: Project current velocity onto the direction vector
    float projection = this->_velocity.get_dot(direction);

    // NOTE: Calculate difference needed to set velocity to power
    float projection_delta = power - projection;

    // NOTE: Add delta along the direction vector to velocity
    this->_velocity.add(direction * projection_delta);

    this->_is_sleeping = false;
}


void RigidBody::change_velocity(Vec2 new_velocity) {
    this->_velocity = new_velocity;

    this->_is_sleeping = false;
}

float RigidBody::get_mass() const {
    return this->_mass;
}

float RigidBody::get_bounciness() const {
    return this->_bounciness;
}

float RigidBody::get_friction() const {
    return this->_friction;
}

Vec2 RigidBody::get_velocity() const {
    return this->_velocity;
}

bool RigidBody::uses_gravity() const {
    return this->_uses_gravity;
}

void RigidBody::set_uses_gravity(bool uses_gravity) {
    this->_uses_gravity = uses_gravity;
}

bool RigidBody::is_static() const {
    return this->_is_static;
}

bool RigidBody::is_sleeping() const {
    return this->_is_sleeping;
}

void RigidBody::put_to_sleep() {
    this->_is_sleeping = true;
}

float RigidBody::get_low_velocity_time() const {
    return this->_low_velocity_time;
}

void RigidBody::set_low_velocity_time(float time) {
    this->_low_velocity_time = time;
}
