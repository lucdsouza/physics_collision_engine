#ifndef INCLUDE_COLLISION_COLLISIONGRID_H
#define INCLUDE_COLLISION_COLLISIONGRID_H

#include "vec/Vec2.hpp"
#include "CollisionBody.hpp"
#include <vector>
#include <array>
#include <unordered_map>
#include <memory>


/**
* @brief Defines a collision grid that groups collision cells used to
* optimize collision checks.
*/
class CollisionGrid {
    public:
/**
* @brief A collision cell is generated based on the x and y positions of
* the body so it surrounds it.
*
* A collision cell is generated based on the x and y positions of
* the body so it surrounds it. It also generates the neighbours ids to
* easily check for collisions between them.
*
*/
        class CollisionCell {
            public:
                CollisionCell(int x, int y);

/**
* @brief Appends a body to the cell.
*
* @param body The CollisionBody that will be appended.
*/
                void add(std::weak_ptr<CollisionBody> body);

/**
* @brief Removes all the bodies in the cell.
*/
                void clear();

/**
* @brief Returns the cell unique id.
*
* @return the cell id.
*/
                int get_id() const;

/**
* @brief Returns an constant iterator to loop through the bodies.
*
* @return a constant iterator.
*/
                std::vector<std::weak_ptr<CollisionBody>>::const_iterator
                    bodies_cbegin() const;
/**
* @brief Returns an constant end iterator to check if the iteration is complete.
*
* @return a constant end iterator.
*/
                std::vector<std::weak_ptr<CollisionBody>>::const_iterator
                    bodies_cend() const;

/**
* @brief Returns an constant iterator to loop through the neighbours.
*
* @return a constant iterator.
*/
                std::array<int, 9>::const_iterator neighbours_cbegin() const;

/**
* @brief Returns an constant end iterator to check if the iteration is complete.
*
* @return a constant end iterator.
*/
                std::array<int, 9>::const_iterator neighbours_cend() const;

            private:
                Vec2 _bounds;
                int _id;
                std::vector<std::weak_ptr<CollisionBody>> _bodies;
                std::array<int, 9> _neighbours;

/**
* @brief Generates a unique id for the cell based on its x and y using Cantor Pairing.
*
* @return The cell id.
*/
                int _generate_id(int x, int y);

/**
* @brief Generates the ids of the cell's neighbours.
*
*/
                void _generate_neighbours();
        };

        using CollisionCellsMap =
            std::unordered_map<int, std::shared_ptr<CollisionCell>>;

        CollisionGrid(int cell_size);

/**
* @brief Overloads the brackets to easily access a cell by its id.
*
* @param id The cell id.
* @return The cell linked to the served id.
*/
        const std::shared_ptr<CollisionCell> operator[](const int& id) const;

/**
* @brief Appends a CollisionBody to its respective cell.
*
* @param body The body to be added.
*/
        void add(std::shared_ptr<CollisionBody> body);

/**
* @brief Checks if a cell exists in the specified id.
*
* @param id The id to be checked.
* @return Returns true if a cell exists with that id.
*/
        bool exists(int id);

/**
* @brief Removes all the cells.
*
*/
        void clear();

/**
* @brief Returns an constant iterator to loop through the cells.
*
* @return a constant iterator.
*/
        CollisionCellsMap::const_iterator cbegin() const;

/**
* @brief Returns an constant end iterator to check if the iteration is complete.
*
* @return a constant end iterator.
*/
        CollisionCellsMap::const_iterator cend() const;

    private:
        int _cell_size;
        CollisionCellsMap _cells;

        void _add_to_cell(int x, int y, std::shared_ptr<CollisionBody> body);
};

#endif
