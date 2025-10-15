#ifndef INCLUDE_COLLISION_COLLISIONBODY_H
#define INCLUDE_COLLISION_COLLISIONBODY_H

#include "vec/Vec2.hpp"
#include <memory>


class Node;     // NOTE: Added to fix circular dependency error.
                // Both Node and RigidBody depends on each other, but
                // RigidBody can wait.

/**
* @brief Represents a point for collision checks.
*
* Represents a point collision bound and its behavior.
*/
class CollisionBody {
    public:
/**
* @brief Constructor of the CollisionBody.
*
* @param id An unique identification used to differentiate CollisionBodies.
* @param position The position of the parent, usually it is the center.
* @param is_static Indicates if the CollisionBody should move the parent
* when a collision happens.
*/
        CollisionBody(
            int id,
            std::weak_ptr<Vec2> position,
            bool is_static
        );

        virtual ~CollisionBody() = default;

        bool operator==(const CollisionBody& other);

/**
* @brief Calculates the closest point from another CollisionBody.
*
* Calculates the closest inner point from its center to another
* CollisionBody. Since it is a point, the closest point is always its
* center.
*
* @param body The closest point returned will be relative to this body.
* @return The closest point.
*/
        virtual Vec2 get_closest_point(const CollisionBody& body) const;

/**
* @brief Moves the CollisionBody and its parent.
*
* Used to move the CollisionBody and its parent, usually when a
* collision happens.
*
* @param value A vector describing how much and which direction the
* body should move.
* @param collision_point The point where the collision happened, used
* to verify which point of the body should move.
*/
        virtual void move(Vec2 value, Vec2 collision_point);

/**
* @brief Returns the CollisionBody's id.
*
* @return The CollisionBody's id.
*/
        int get_id() const;

/**
* @brief Returns the CollisionBody's current position.
*
* @return The CollisionBody's current position.
*/
        Vec2 get_position() const;

/**
* @brief Returns the CollisionBody's radius.
*
* @return The CollisionBody's radius.
*/
        float get_radius() const;

/**
* @brief Returns if the CollisionBody should move on collision or not.
*
* @return True if the CollisionBody should move on collision.
*/
        bool is_static() const;

    protected:
        float __radius=0.0f;       // IMPORTANT: Degenerates the circle to
                                // make it a point.

    private:
        int _id;
        std::weak_ptr<Vec2> _position;
        bool _is_static;
};

#endif
