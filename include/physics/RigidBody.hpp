#ifndef INCLUDE_PHYSICS_RIGIDBODY_H
#define INCLUDE_PHYSICS_RIGIDBODY_H

#include "vec/Vec2.hpp"
#include <memory>


class Node; // NOTE: Added to fix circular dependency error.
            // Both Node and RigidBody depends on each other, but
            // RigidBody can wait.

class RigidBody {
    public:
        RigidBody(
            std::weak_ptr<Vec2> position,
            float mass,
            float bounciness,
            float friction
        );
        RigidBody(
            std::weak_ptr<Vec2> position,
            std::weak_ptr<Vec2> end_position,
            float mass,
            float bounciness,
            float friction
        );
        RigidBody(
            std::weak_ptr<Vec2> position,
            float mass,
            float bounciness,
            float friction,
            bool uses_gravity,
            bool is_static
        );
        RigidBody(
            std::weak_ptr<Vec2> position,
            std::weak_ptr<Vec2> end_position,
            float mass,
            float bounciness,
            float friction,
            bool uses_gravity,
            bool is_static
        );
        void update(float deltatime);
        void add_force(Vec2 force, float deltatime);
        void add_acceleration(Vec2 force, float deltatime);
        void add_impulse(float power, float angle);
        void set_velocity_along_angle(float power, float angle);
        void change_velocity(Vec2 velocity);
        float get_mass() const;
        float get_bounciness() const;
        float get_friction() const;
        Vec2 get_velocity() const;
        bool uses_gravity() const;
        void set_uses_gravity(bool uses_gravity);
        bool is_static() const;
        bool is_sleeping() const;
        void put_to_sleep();
        void update_old_position();
        float get_low_velocity_time() const;
        void set_low_velocity_time(float time);

    private:
        std::weak_ptr<Vec2> _position;
        std::weak_ptr<Vec2> _end_position;
        float _mass;
        float _bounciness;
        float _friction;
        bool _uses_gravity;
        bool _is_static;
        bool _is_sleeping=false;
        Vec2 _velocity=Vec2(0.0f, 1.0f);
        float _low_velocity_time;
};

#endif
