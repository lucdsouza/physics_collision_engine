#ifndef INCLUDE_PHYSICS_PHYSICSENGINE_H
#define INCLUDE_PHYSICS_PHYSICSENGINE_H

#include "vec/Vec2.hpp"
#include "observer/Observer.hpp"
#include "physics/RigidBody.hpp"
#include <vector>
#include <memory>


enum PhysicsEventType {
    BODY_PUT_TO_SLEEP,
    GRAVITY_APPLIED,
    COLLISION_HAPPENED
};

struct PhysicsEvent {
    std::weak_ptr<RigidBody> body;
    std::weak_ptr<RigidBody> other;
};

class PhysicsEngine : public Observer<PhysicsEvent> {
    public:
        PhysicsEngine(float physics_scale);
        PhysicsEngine(float physics_scale, float gravity);
        void update(float deltatime);
        void update_physics_time();
        void add(std::weak_ptr<RigidBody> body);
        void handle_collision(
            std::shared_ptr<RigidBody> body,
            std::shared_ptr<RigidBody> other,
            Vec2 body_closest_point,
            Vec2 other_closest_point,
            float deltatime
        );

    private:
        std::vector<std::weak_ptr<RigidBody>> _bodies;
        float _physics_scale=1.0f;
        Vec2 _gravity=Vec2(0, 9.8f);
        float _sleep_threshold_time=1.0f;

        void _set_physics_time(float deltatime);
        void _apply_gravity(std::shared_ptr<RigidBody> body, float deltatime);
        float _calc_conservation(
            Vec2 normal,
            Vec2 velocity1,
            Vec2 velocity2,
            float mass1,
            float mass2
        );
        float _calc_restitution(
            float velocity,
            float bounciness1,
            float bounciness2
        );
        Vec2 _calc_gravity_along_tangent(Vec2 tangent);
        Vec2 _calc_friction(
            Vec2 normal,
            Vec2 normal_tangent,
            Vec2 velocity,
            float mass,
            float friction,
            float deltatime
        );
        void _put_to_sleep(std::shared_ptr<RigidBody> body, float deltatime);
};

#endif
