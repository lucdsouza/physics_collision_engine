#include "collision/CollisionGrid.hpp"
#include "collision/CapsuleCollisionBody.hpp"
#include <cmath>


CollisionGrid::CollisionGrid(
    int cell_size
) : _cell_size(cell_size) {}

void CollisionGrid::add(
    std::shared_ptr<CollisionBody> body
) {
    std::shared_ptr<CapsuleCollisionBody> capsule_body =
    std::dynamic_pointer_cast<CapsuleCollisionBody>(
        body
    );

    if (capsule_body) {
        Vec2 position = capsule_body->get_position();
        Vec2 end_position = capsule_body->get_end_position();
        float radius = capsule_body->get_radius();

        // NOTE: Capsule bounding rectangle.
        float min_x = std::min(position.get_x(), end_position.get_x()) - radius;
        float max_x = std::max(position.get_x(), end_position.get_x()) + radius;
        float min_y = std::min(position.get_y(), end_position.get_y()) - radius;
        float max_y = std::max(position.get_y(), end_position.get_y()) + radius;

        // NOTE: Calculates which grid cells the capsule overlaps.
        int min_cell_x = std::floor(min_x / this->_cell_size);
        int max_cell_x = std::floor(max_x / this->_cell_size);
        int min_cell_y = std::floor(min_y / this->_cell_size);
        int max_cell_y = std::floor(max_y / this->_cell_size);

        // NOTE: Append the capsule to all the grid cells it overlaps.
        for (int cell_x=min_cell_x; cell_x < max_cell_x + 1; ++cell_x) {
            for (
                int cell_y=min_cell_y; cell_y < max_cell_y + 1; ++cell_y
            ) {
                this->_add_to_cell(cell_x, cell_y, capsule_body);
            }
        }

    } else {
        Vec2 position = body->get_position();

        this->_add_to_cell(
            std::floor(position.get_x() / this->_cell_size),
            std::floor(position.get_y() / this->_cell_size),
            body
        );
    }
}

void CollisionGrid::_add_to_cell(
    int x,
    int y,
    std::shared_ptr<CollisionBody> body
) {
    int id = CollisionCell(x, y).get_id();
    std::shared_ptr<CollisionCell> cell_reference = this->_cells[id];

    if (!cell_reference) {
        cell_reference = std::make_shared<CollisionCell>(x, y);
        this->_cells[id] = cell_reference;
    }

    cell_reference->add(body);
}

bool CollisionGrid::exists(int id) {
    return this->_cells.count(id) > 0;
}

void CollisionGrid::clear() {
    this->_cells.clear();
}

const std::shared_ptr<CollisionGrid::CollisionCell>
    CollisionGrid::operator[](const int& id) const {
        return this->_cells.at(id);
    }

CollisionGrid::CollisionCellsMap::const_iterator
    CollisionGrid::cbegin() const {
        return this->_cells.cbegin();
    }

CollisionGrid::CollisionCellsMap::const_iterator
    CollisionGrid::cend() const {
        return this->_cells.cend();
    }

CollisionGrid::CollisionCell::CollisionCell(
    int x, int y
) : _bounds(x, y) {
    this->_id = this->_generate_id(
        this->_bounds.get_x(),
        this->_bounds.get_y()
    );

    this->_generate_neighbours();
}

void CollisionGrid::CollisionCell::add(
    std::weak_ptr<CollisionBody> body
) {
    this->_bodies.push_back(body);
}

void CollisionGrid::CollisionCell::clear() {
    this->_bodies.clear();
}

int CollisionGrid::CollisionCell::get_id() const {
    return this->_id;
}

std::vector<std::weak_ptr<CollisionBody>>::const_iterator
    CollisionGrid::CollisionCell::bodies_cbegin() const {
        return this->_bodies.cbegin();

    }

std::vector<std::weak_ptr<CollisionBody>>::const_iterator
    CollisionGrid::CollisionCell::bodies_cend() const {
        return this->_bodies.cend();
    }

std::array<int, 9>::const_iterator
    CollisionGrid::CollisionCell::neighbours_cbegin() const {
        return this->_neighbours.cbegin();
    }

std::array<int, 9>::const_iterator
    CollisionGrid::CollisionCell::neighbours_cend() const {
        return this->_neighbours.cend();
    }

int CollisionGrid::CollisionCell::_generate_id(int x, int y) {
    x = (x >= 0) ? (2 * x) : (-2 * x -1);
    y = (y >= 0) ? (2 * y) : (-2 * y -1);

    return ((x + y) * (x + y + 1) / 2) + y; // NOTE: Uses Cantor Pairing
                                            // to generate unique int ids.
}

void CollisionGrid::CollisionCell::_generate_neighbours() {
    // NOTE: Generates and stores the id of each possible neighbour cell.
    int idx = 0;
    for (int x : {-1, 0, 1}) {
        for (int y : {-1, 0, 1}) {
            // if (x == 0 && y == 0) continue;

            int neighbour_id = this->_generate_id(
                this->_bounds.get_x() + x,
                this->_bounds.get_y() + y
            );

            this->_neighbours[idx] = neighbour_id;
            idx++;
        }
    }
}
