#ifndef INCLUDE_COLLISION_CIRCLECOLLISIONBODY_H
#define INCLUDE_COLLISION_CIRCLECOLLISIONBODY_H

#include "vec/Vec2.hpp"
#include "CollisionBody.hpp"
#include <memory>


/**
* @brief Represents a circle for collision checks.
*
* Represents a circle collision bound and its behavior.
*/
class CircleCollisionBody : public CollisionBody {
    public:
        CircleCollisionBody(
            int id,
            std::weak_ptr<Vec2> position,
            float radius,
            bool is_static
        );
};

#endif
