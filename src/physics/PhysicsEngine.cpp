#include "physics/PhysicsEngine.hpp"
#include <limits>
#include <iostream>

PhysicsEngine::PhysicsEngine(
    float physics_scale
) : _physics_scale(physics_scale) {
    this->_sleep_threshold_time = 3.0f;
}

PhysicsEngine::PhysicsEngine(
    float physics_scale,
    float gravity
) : _physics_scale(physics_scale), _gravity(Vec2(0, gravity)) {
    this->_sleep_threshold_time = 5.0f;
}

void PhysicsEngine::update(float deltatime) {

    std::vector<std::weak_ptr<RigidBody>>::iterator it = this->_bodies.begin();

    for (; it != this->_bodies.end(); ++it) {
        if (std::shared_ptr<RigidBody> body = it->lock()) {
            if (body->is_sleeping()) continue;

            this->_put_to_sleep(body, deltatime);

            if (body->is_sleeping()) continue;

            this->_apply_gravity(body, deltatime);

            body->update(deltatime);

            this->notify(
                PhysicsEventType::GRAVITY_APPLIED,
                { body, std::weak_ptr<RigidBody>() }
            );
        }
    }
}

void PhysicsEngine::add(std::weak_ptr<RigidBody> body) {
    this->_bodies.push_back(body);

    if (std::shared_ptr<RigidBody> shared_body = body.lock()) {
        if (shared_body->is_static()) return;

        // shared_body->change_velocity(this->_gravity * this->_physics_scale * 1.3f);
    }
}

void PhysicsEngine::_apply_gravity(
    std::shared_ptr<RigidBody> body,
    float deltatime
) {
    if (body->uses_gravity()) {
        body->add_acceleration(this->_gravity * this->_physics_scale, deltatime);
    }
}

void PhysicsEngine::handle_collision(
    std::shared_ptr<RigidBody> body,
    std::shared_ptr<RigidBody> other,
    Vec2 body_closest_point,
    Vec2 other_closest_point,
    float deltatime
) {
    if (body->is_static() && other->is_static()) return;

    Vec2 normal = (body_closest_point - other_closest_point).get_normal();
    Vec2 normal_tangent = Vec2(-normal.get_y(), normal.get_x());

    Vec2 body_velocity = body->get_velocity();
    Vec2 other_velocity = other->get_velocity();

    float body_mass = body->is_static() ? std::numeric_limits<float>::max() : body->get_mass();
    float other_mass = other->is_static() ? std::numeric_limits<float>::max() : other->get_mass();
    // NOTE: Impulse scalar
    float body_inverse_mass = 1.0f / body_mass;
    float other_inverse_mass = 1.0f / other_mass;

    // NOTE: Bounciness
    float restitution = (body->get_bounciness() + other->get_bounciness()) / 2.0f;

    Vec2 relative_velocity = body_velocity - other_velocity;
    float velocity_along_normal = relative_velocity.get_dot(normal);

    if (velocity_along_normal > 0) return;

    // NOTE: Impulse scalar
    float impuse_scalar = -(1 + restitution) * velocity_along_normal;
    impuse_scalar /= (body_inverse_mass + other_inverse_mass);

    // NOTE: Impulse along normal
    Vec2 impulse = normal * impuse_scalar;

    if (!body->is_static()) {
        body->change_velocity(body_velocity + impulse * body_inverse_mass);
    }

    if (!other->is_static()) {
        other->change_velocity(other_velocity - impulse * other_inverse_mass);
    }

    // NOTE: Recalculating for friction...
    body_velocity = body->get_velocity();
    other_velocity = other->get_velocity();
    relative_velocity = body_velocity - other_velocity;

    // NOTE: Tangential velocity component
    float vel_along_tangent = relative_velocity.get_dot(normal_tangent);

    float friction = (body->get_friction() + other->get_friction()) / 2;

    // NOTE: Friction impulse scalar
    impuse_scalar = -vel_along_tangent;
    impuse_scalar /= (body_inverse_mass + other_inverse_mass);

    // NOTE: Clamp friction impulse magnitude by Coulomb’s law
    float friction_impulse_magnitude = std::abs(impuse_scalar) * friction;
    if (std::abs(impuse_scalar) > friction_impulse_magnitude) {
        impuse_scalar = (impuse_scalar > 0 ? 1 : -1) * friction_impulse_magnitude;
    }

    Vec2 friction_impulse = normal_tangent * impuse_scalar;

    // NOTE: Projects gravity along tangent
    float gravity_along_tangent_mag = this->_gravity.get_dot(normal_tangent) * this->_physics_scale;
    Vec2 gravity_along_tangent = normal_tangent * gravity_along_tangent_mag;

    if (!body->is_static()) {
        body->change_velocity(body->get_velocity() + friction_impulse * other_inverse_mass);

        body->add_acceleration(gravity_along_tangent, deltatime);
    }

    if (!other->is_static()) {
        other->change_velocity(other->get_velocity() - friction_impulse * other_inverse_mass);

        other->add_acceleration(gravity_along_tangent, deltatime);
    }

    if (!body->is_static() or !other->is_static()) {
        this->notify(
            PhysicsEventType::COLLISION_HAPPENED,
            { body, other }
        );
    }
}

float PhysicsEngine::_calc_conservation(
    Vec2 normal,
    Vec2 velocity1,
    Vec2 velocity2,
    float mass1,
    float mass2
) {
    float dot_normal1 = velocity1.get_dot(normal);
    float dot_normal2 = velocity2.get_dot(normal);

    // NOTE: Velocity post-collision.
    return (
        (dot_normal1 * (mass1 - mass2) + dot_normal2 * 2.0f * mass2)
    ) / (mass1 + mass2);
}

float PhysicsEngine::_calc_restitution(
    float velocity,
    float bounciness1,
    float bounciness2
) {
    return velocity * ((bounciness1 + bounciness2) / 2);
}

Vec2 PhysicsEngine::_calc_gravity_along_tangent(
    Vec2 tangent
) {
    return tangent *  (this->_gravity * this->_physics_scale).get_dot(tangent);
}

Vec2 PhysicsEngine::_calc_friction(
    Vec2 normal,
    Vec2 normal_tangent,
    Vec2 velocity,
    float mass,
    float friction,
    float deltatime
) {
    float velocity_over_tangent = velocity.get_dot(normal_tangent);

    return ((normal_tangent * -1.0f) * velocity_over_tangent * friction * mass
                * (this->_gravity * this->_physics_scale).get_magnitude());
}

void PhysicsEngine::_put_to_sleep(
    std::shared_ptr<RigidBody> body,
    float deltatime
) {
    if (body->is_static() || body->is_sleeping()) return;

    if (body->get_low_velocity_time() > this->_sleep_threshold_time) {
        // body->change_velocity(Vec2(0, 0));
        // body->put_to_sleep();

        this->notify(
            PhysicsEventType::BODY_PUT_TO_SLEEP,
            { body, std::weak_ptr<RigidBody>() }
        );

        return;
    }

    if (body->get_velocity().get_magnitude() < 8.0f) {
        body->set_low_velocity_time(body->get_low_velocity_time() + deltatime);

    } else {
            body->set_low_velocity_time(0.0f);
        }
}
