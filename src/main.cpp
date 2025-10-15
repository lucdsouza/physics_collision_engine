#include "vec/Vec2.hpp"
#include "physics/RigidBody.hpp"
#include "physics/PhysicsEngine.hpp"
#include "collision/CircleCollisionBody.hpp"
#include "collision/CapsuleCollisionBody.hpp"
#include "collision/CollisionEngine.hpp"
#include <iostream>
#include <stdexcept>
#include <vector>
#include <cmath>

#include <allegro5/allegro5.h>
#include <allegro5/allegro_primitives.h>


void draw_filled_capsule(float left_center_x, float left_center_y, float right_center_x, float right_center_y, float radius, ALLEGRO_COLOR color) {
    // Vector from left_center to right_center
    float dx = right_center_x - left_center_x;
    float dy = right_center_y - left_center_y;
    float length = std::sqrt(dx*dx + dy*dy);

    // Normalize direction vector
    float nx = dx / length;
    float ny = dy / length;

    // Perpendicular vector to direction vector
    float px = -ny * radius;
    float py = nx * radius;

    // Four corners of the rectangle part
    float verts[8] = {
        left_center_x + px, left_center_y + py, // top-left corner
        right_center_x + px, right_center_y + py, // top-right
        right_center_x - px, right_center_y - py, // bottom-right
        left_center_x - px, left_center_y - py  // bottom-left
    };

    al_draw_filled_polygon(verts, 4, color);

    // Draw the two end circles
    al_draw_filled_circle(left_center_x, left_center_y, radius, color);
    al_draw_filled_circle(right_center_x, right_center_y, radius, color);
}

int main()
{
    // ====================ALLEGRO INITIALIZATION======================
    if (!al_init())
        throw std::runtime_error("Could not initialize Allegro Library.");

    if (!al_init_primitives_addon())
        throw std::runtime_error("Could not initialize Allegro primitives.");

    // ======================GAME INITIALIZATION=======================
    ALLEGRO_DISPLAY *display = al_create_display(800, 600);
    ALLEGRO_TIMER *timer = al_create_timer(1.0 / 60);
    ALLEGRO_EVENT_QUEUE *queue = al_create_event_queue();
    al_register_event_source(queue, al_get_display_event_source(display));
    al_register_event_source(queue, al_get_timer_event_source(timer));

    al_start_timer(timer);

    bool running = true;
    ALLEGRO_EVENT event;

    CollisionEngine collision_engine;
    PhysicsEngine physics_engine(200.0f);

    // BALL 1
    std::shared_ptr<Vec2> ball1_pos = std::make_shared<Vec2>(400, 100);
    std::shared_ptr<RigidBody> ball1_rigid_body = std::make_shared<RigidBody>(
        ball1_pos, 10, 0.82f, 0.0f
    );
    std::shared_ptr<CircleCollisionBody>
        ball1_collision_body = std::make_shared<CircleCollisionBody>(
        0, ball1_pos, 25, false
    );

    // BALL 2
    std::shared_ptr<Vec2> ball2_pos = std::make_shared<Vec2>(400, 20);
    std::shared_ptr<RigidBody> ball2_rigid_body = std::make_shared<RigidBody>(
        ball2_pos, 10, 0.82f, 0.0f
    );
    std::shared_ptr<CircleCollisionBody>
        ball2_collision_body = std::make_shared<CircleCollisionBody>(
        1, ball2_pos, 25, false
    );

    // FLOOR 1
    std::shared_ptr<Vec2> floor1_pos_start = std::make_shared<Vec2>(
        -200,
        500
    );
    std::shared_ptr<Vec2> floor1_pos_end = std::make_shared<Vec2>(
        800,
        575
    );
    std::shared_ptr<RigidBody> floor1_rigid_body = std::make_shared<RigidBody>(
        floor1_pos_start, 1.0f, 0.82f, 0.0f, false, true
    );
    std::shared_ptr<CapsuleCollisionBody>
        floor1_collision_body = std::make_shared<CapsuleCollisionBody>(
        99, floor1_pos_start, floor1_pos_end, 25, true
    );

    // FLOOR 2
    std::shared_ptr<Vec2> floor2_pos_start = std::make_shared<Vec2>(
        600,
        700
    );
    std::shared_ptr<Vec2> floor2_pos_end = std::make_shared<Vec2>(
        800,
        0
    );
    std::shared_ptr<RigidBody> floor2_rigid_body = std::make_shared<RigidBody>(
        floor2_pos_start, 1.0f, 0.82f, 0.0f, false, true
    );
    std::shared_ptr<CapsuleCollisionBody>
        floor2_collision_body = std::make_shared<CapsuleCollisionBody>(
        99, floor2_pos_start, floor2_pos_end, 25, true
    );

    physics_engine.add(ball1_rigid_body);
    physics_engine.add(ball2_rigid_body);
    physics_engine.add(floor1_rigid_body);
    physics_engine.add(floor2_rigid_body);
    collision_engine.add(ball1_collision_body);
    collision_engine.add(ball2_collision_body);
    collision_engine.add(floor1_collision_body);
    collision_engine.add(floor2_collision_body);

    std::vector<std::pair<std::shared_ptr<RigidBody>, std::shared_ptr<CollisionBody>>> bodies;
    bodies.push_back(std::make_pair(ball1_rigid_body, ball1_collision_body));
    bodies.push_back(std::make_pair(ball2_rigid_body, ball2_collision_body));
    bodies.push_back(std::make_pair(floor1_rigid_body, floor1_collision_body));
    bodies.push_back(std::make_pair(floor2_rigid_body, floor2_collision_body));

    std::vector<std::shared_ptr<CollisionEngine::Callback>> collision_engine_callbacks;
    collision_engine_callbacks.push_back(
        collision_engine.subscribe(
            CollisionEventType::BODIES_COLLISION_RESOLVED,
            [bodies, &physics_engine](CollisionEvent data) {
                std::shared_ptr<CollisionBody> body1 = data.pair.first.lock();
                std::shared_ptr<CollisionBody> body2 = data.pair.second.lock();

                if (body1 && body2) {
                    std::cout << "BODIES_COLLISION_RESOLVED: " << body1->get_position();
                        std::cout << " " << body2->get_position() << std::endl;

                    auto it = bodies.cbegin();
                    std::shared_ptr<RigidBody> rbody1;
                    std::shared_ptr<RigidBody> rbody2;

                    for (; it != bodies.cend(); ++it) {
                        if (it->second == body1) {
                            
                            rbody1 = it->first;
                        } else if (it->second == body2) {
                            rbody2 = it->first;
                        }
                    }
                    
                    physics_engine.handle_collision(
                        rbody1,
                        rbody2,
                        body1->get_closest_point(*(body2)),
                        body2->get_closest_point(*(body1)),
                        0.015f
                    );
                }
            }
        )
    );

    while (running) {
        al_wait_for_event(queue, &event);

        if (event.type == ALLEGRO_EVENT_TIMER) {
            physics_engine.update(0.015f);
            collision_engine.update();

            al_clear_to_color(al_map_rgb(0, 0, 0));

            draw_filled_capsule(
                floor1_pos_start->get_x(),
                floor1_pos_start->get_y(),
                floor1_pos_end->get_x(),
                floor1_pos_end->get_y(),
                25,
                al_map_rgb(100, 100, 100)  
            );

            draw_filled_capsule(
                floor2_pos_start->get_x(),
                floor2_pos_start->get_y(),
                floor2_pos_end->get_x(),
                floor2_pos_end->get_y(),
                25,
                al_map_rgb(100, 100, 100)  
            );

            al_draw_filled_circle(ball1_pos->get_x(), ball1_pos->get_y(), 25, al_map_rgb(255, 255, 255));

            al_draw_filled_circle(ball2_pos->get_x(), ball2_pos->get_y(), 25, al_map_rgb(255, 0, 0));

            al_flip_display();
        }
        else if (event.type == ALLEGRO_EVENT_DISPLAY_CLOSE) {
            running = false;
        }
    }

    // Cleanup
    al_destroy_timer(timer);
    al_destroy_display(display);
    al_destroy_event_queue(queue);

    return 0;
}
