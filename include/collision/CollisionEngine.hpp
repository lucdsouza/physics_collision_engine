#ifndef INCLUDE_COLLISION_COLLISIONENGINE_H
#define INCLUDE_COLLISION_COLLISIONENGINE_H

#include "observer/Observer.hpp"
#include "vec/Vec2.hpp"
#include "CollisionBody.hpp"
#include "CollisionGrid.hpp"
#include <utility>
#include <vector>
#include <memory>


/**
* @brief Object sent when an event is notified by the CollisionEngine.
*
*/
struct CollisionEvent {
    std::pair<std::weak_ptr<CollisionBody>, std::weak_ptr<CollisionBody>> pair;
};

/**
* @brief All possible event types for the CollisionEngine.
*
*/
enum CollisionEventType {
    /** Emmited when two bodies collides. */
    BODIES_COLLIDED,
    /** Emmited when the collision between two bodies is solved. */
    BODIES_COLLISION_RESOLVED
};

/**
* @brief Checks and resolves collision conflicts.
*
* Class that groups CollisionBodies and automatically check for
* collisions and resolve them for non-static bodies. It is able to have
* subscribers to listen when changes occurs.
*/
class CollisionEngine : public Observer<CollisionEvent> {
    public:
        using CollisionPair =
            std::pair<std::shared_ptr<CollisionBody>, std::shared_ptr<CollisionBody>>;

            using WeakCollisionPair =
            std::pair<std::weak_ptr<CollisionBody>, std::weak_ptr<CollisionBody>>;

        CollisionEngine();

/**
* @brief Includes a CollisionBody for collision checks.
*
* @param body The CollisionBody that will be added.
*/
        void add(std::weak_ptr<CollisionBody> body);
        std::weak_ptr<CollisionBody> check_collision_with(
            CollisionBody& body
        );

/**
* @brief When called the Collision Engine will check and resolve collisions once.
*
*/
        void update();

    private:
        std::vector<std::weak_ptr<CollisionBody>> _bodies;
        CollisionGrid _collision_grid;
        std::vector<WeakCollisionPair> _collision_pairs;

/**
* @brief Cicles through all bodies and append them to collision cells
* organized in a grid.
*
*/
        void _generate_collision_grid();

/**
* @brief Loops through all bodies to check for collisions between them.
*
*/
        void _check_collision();

/**
* @brief Loops though all neighbours to check for collisions with the body.
*
* @param body The body that will be checked against its neighbours.
* @param cell The cell the body is in.
*/
        void _check_body_collision(
            std::shared_ptr<CollisionBody>& body,
            std::shared_ptr<CollisionGrid::CollisionCell> cell
        );

/**
* @brief Decides how each body will be displaced in case that a collision
* happens.
*
* @param pair The pair that collided with each other.
* @param imaginary_pair The points of collision of each body.
*/
        void _handle_collision(
            CollisionPair& pair,
            const std::pair<Vec2, Vec2>& imaginary_pair
        );

/**
* @brief Checks if the pair has already been checked to avoid unecessary
* calculations.
*
* @param pair The pair that will be checked.
* @return Returns True if the pair has already been checked.
*/
        bool _is_pair_already_checked(const CollisionPair& pair);

/**
* @brief Gets the imaginary circles from the two bodies to be used for
* collision checks.
*
* @param pair The pair two get the imaginary circles from.
* @return Returns a pair with the imaginary circles.
*/
        std::pair<Vec2, Vec2> _get_imaginary_circles(
            const CollisionPair& pair
        );

/**
* @brief Check if two bodies overlaps, collides, with each other.
*
* @param pair The pair that will be.
* @param imaginary_pair The points of collision of each body.
* @return Returns true if the bodies overlaps.
*/
        bool _check_overlap(
            const CollisionPair& pair,
            const std::pair<Vec2, Vec2>& imaginary_pair
        ) const;

/**
* @brief Calculates how much to displace the bodies to resolve the collision.
*
* @param pair The pair that will be displaced.
* @param imaginary_pair The points of collision of each body.
* @param displace_both Adjusts the result if one or both needs to be displaced.
* @return a vector indicating how much to displace the bodies.
*/
        Vec2 _calculate_displacement(
            const CollisionPair& pair,
            const std::pair<Vec2, Vec2>& imaginary_pair,
            bool displace_both
        ) const;
};

#endif