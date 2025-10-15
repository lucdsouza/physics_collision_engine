#ifndef INCLUDE_COLLISION_CAPSULECOLLISIONBODY_H
#define INCLUDE_COLLISION_CAPSULECOLLISIONBODY_H

#include "vec/Vec2.hpp"
#include "CollisionBody.hpp"
#include <memory>


/**
* @brief Represents a capsule for collision checks.
*
* Represents a capsule collision bound and its behavior.
*/
class CapsuleCollisionBody : public CollisionBody {
    public:
        CapsuleCollisionBody(
            int id,
            std::weak_ptr<Vec2> position,
            std::weak_ptr<Vec2> end_position,
            float radius,
            bool is_static
        );

/**
* @brief Calculates the closest point from another CollisionBody.
*
* Calculates the closest inner point from its center to another
* CollisionBody.
*
* @param body The closest point returned will be relative to this body.
* @return The closest point.
*/
        virtual Vec2 get_closest_point(const CollisionBody& body) const override;

/**
* @brief Moves the CapsuleCollisionBody and its parent.
*
* Used to move the CapsuleCollisionBody and its parent, usually when a
* collision happens.
*
* @param value A vector describing how much and which direction the
* body should move.
* @param collision_point The point where the collision happened, used
* to verify which point of the body should move.
*/
        virtual void move(Vec2 value, Vec2 collision_point) override;

/**
* @brief Returns the end point of the capsule.
*
* @return The end position of the capsule.
*/
        Vec2 get_end_position() const;

    private:
        std::weak_ptr<Vec2> _end_position;
};

#endif