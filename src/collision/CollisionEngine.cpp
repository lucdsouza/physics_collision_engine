#include "collision/CollisionEngine.hpp"
#include <algorithm>


CollisionEngine::CollisionEngine() : _collision_grid(200) {}
void CollisionEngine::add(
    std::weak_ptr<CollisionBody> body
) {
    this->_bodies.push_back(body);
}

void CollisionEngine::update() {
    this->_collision_grid.clear();
    this->_collision_pairs.clear();

    this->_generate_collision_grid();

    this->_check_collision();
}

void CollisionEngine::_generate_collision_grid() {
    std::vector<std::weak_ptr<CollisionBody>>::const_iterator
        it = this->_bodies.cbegin();

    for (; it != this->_bodies.cend(); ++it) {
        if (std::shared_ptr<CollisionBody> body = it->lock()) {
            this->_collision_grid.add(body);

        } else {
            std::clog << "Warning: Weak pointer expired in _generate_collision_grid!" << std::endl;
        }
    }
}

void CollisionEngine::_check_collision() {
    CollisionGrid::CollisionCellsMap::const_iterator
        cell = this->_collision_grid.cbegin();

    for (; cell != this->_collision_grid.cend(); ++cell) {
        if (!cell->second) {
            std::clog << "Warning: CollisionCell expired in _check_collision!" << std::endl;
        }

        std::vector<std::weak_ptr<CollisionBody>>::const_iterator
            it = cell->second->bodies_cbegin();

        for (; it != cell->second->bodies_cend(); ++it) {
            if (std::shared_ptr<CollisionBody> body = it->lock()) {
                this->_check_body_collision(body, cell->second);

            } else {
                std::clog << "Warning: Weak pointer expired in _check_collision!" << std::endl;
            }
        }
    }
}

void CollisionEngine::_check_body_collision(
    std::shared_ptr<CollisionBody>& body,
    std::shared_ptr<CollisionGrid::CollisionCell> cell
) {
    std::array<int, 9>::const_iterator neighbour = cell->neighbours_cbegin();
    
    for (; neighbour != cell->neighbours_cend(); ++neighbour) {
        if (!this->_collision_grid.exists(*neighbour)) continue;

        std::vector<std::weak_ptr<CollisionBody>>::const_iterator
            it = this->_collision_grid[*neighbour]->bodies_cbegin();

        for (; it != this->_collision_grid[*neighbour]->bodies_cend(); ++it) {
            if (std::shared_ptr<CollisionBody> target = it->lock()) {
                if (body == target) continue;

                CollisionEngine::CollisionPair
                    pair = std::make_pair(body, target);

                // NOTE: There is no need to check or handle collisions
                // between two static bodies.
                if (pair.first->is_static() && pair.second->is_static()) continue;

                if (this->_is_pair_already_checked(pair)) continue;

                // NOTE: Collision checks are generalized by handling
                // a capsule or point as a circle.
                std::pair<Vec2, Vec2>
                    imaginary_pair = this->_get_imaginary_circles(pair);

                if (!this->_check_overlap(pair, imaginary_pair)) continue;

                this->notify(
                    CollisionEventType::BODIES_COLLIDED,
                    { pair }
                );

                this->_handle_collision(pair, imaginary_pair);

                this->_collision_pairs.push_back(pair);

                this->notify(
                    CollisionEventType::BODIES_COLLISION_RESOLVED,
                    { pair }
                );
            }
        }
    }
}

void CollisionEngine::_handle_collision(
    CollisionEngine::CollisionPair& pair,
    const std::pair<Vec2, Vec2>& imaginary_pair
) {
    if (!pair.first->is_static() && !pair.second->is_static()) {
        Vec2 d = this->_calculate_displacement(pair, imaginary_pair, true);

        pair.first->move(d * -1, imaginary_pair.first);

        pair.second->move(d, imaginary_pair.second);

    } else if (!pair.first->is_static()) {
        Vec2 d = this->_calculate_displacement(pair, imaginary_pair, false);

        pair.first->move(d * -1, imaginary_pair.first);

    } else {
        Vec2 d = this->_calculate_displacement(pair, imaginary_pair, false);

        pair.second->move(d, imaginary_pair.second);
    }
}

bool CollisionEngine::_is_pair_already_checked(
    const CollisionEngine::CollisionPair& pair
) {
    std::vector<CollisionEngine::WeakCollisionPair>::const_iterator
        it = std::find_if(
            this->_collision_pairs.cbegin(),
            this->_collision_pairs.cend(),
            [&](
                const CollisionEngine::WeakCollisionPair& other_pair
            ) {
                std::shared_ptr<CollisionBody>
                    sother_pair_first = other_pair.first.lock();
                std::shared_ptr<CollisionBody>
                    sother_pair_second = other_pair.second.lock();

                if (!sother_pair_first || !sother_pair_second) return false;
        
                // NOTE: Checks if the pairs are equal in both orders.
                return (
                    ((sother_pair_first.get() == pair.first.get())
                        && (sother_pair_second.get() == pair.second.get()))
                    || ((sother_pair_first.get() == pair.second.get())
                        && (sother_pair_second.get() == pair.first.get()))
                );
            }
        );

    return it != this->_collision_pairs.cend();
}

std::pair<Vec2, Vec2>
    CollisionEngine::_get_imaginary_circles(
        const CollisionEngine::CollisionPair& pair
    ) {
        Vec2 first_i_circle = pair.first->get_closest_point(
            *(pair.second)
        );
        Vec2 second_i_circle = pair.second->get_closest_point(
            *(pair.first)
        );

        return std::make_pair(first_i_circle, second_i_circle);
    }

bool CollisionEngine::_check_overlap(
    const CollisionEngine::CollisionPair& pair,
    const std::pair<Vec2, Vec2>& imaginary_pair
) const {
    float first_radius = pair.first->get_radius();
    float second_radius = pair.second->get_radius();

    float squared_distance = imaginary_pair.first.get_squared_distance(
        imaginary_pair.second
    );

    float squared_radiis = ((first_radius + second_radius)
                                * (first_radius + second_radius));

    return squared_distance <= squared_radiis;
}

Vec2 CollisionEngine::_calculate_displacement(
    const CollisionEngine::CollisionPair& pair,
    const std::pair<Vec2, Vec2>& imaginary_pair,
    bool displace_both
) const {
    float distance = imaginary_pair.first.get_euclidean_distance(
        imaginary_pair.second
    );
    if (distance == 0) distance = 0.0001f;

    // NOTE: 0.1f is added to increase the separation of the objects
    // to avoid them "touching" each other after displacement.
    float overlap = (
        (distance - pair.first->get_radius() - pair.second->get_radius())
            * (displace_both ? 0.5f : 1.0f)
    );

    Vec2 normal = ((imaginary_pair.first - imaginary_pair.second)
                                / distance);

    Vec2 displacement = normal * overlap;

    if (displacement.get_magnitude() == 0) return Vec2(
        0.0001f, 0.0001f
    );

    return displacement;
}
