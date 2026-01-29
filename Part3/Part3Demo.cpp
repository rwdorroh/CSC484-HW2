#include "../include/SteeringBehaviors.h"
#include <SFML/Graphics.hpp>
#include <iostream>
#include <vector>
#include <cmath>
#include <cstdlib>
#include <ctime>

// ----- Helper: ArriveSteering -----
// This is familiar to the Arrive behavior from part 2 that computes a steering acceleration
// to move the boid toward a target position, slowing as it nears that target.
class ArriveSteering {
public:
    float maxAcceleration;
    float maxSpeed;
    float targetRadius;  // If the boid is within this radius, it is considered to have arrived.
    float slowRadius;    // Inside this radius, deceleration begins.
    float timeToTarget;

    ArriveSteering(float maxAcc = 600.f, float maxSpd = 200.f,
                   float tRadius = 10.f, float sRadius = 80.f, float ttt = 0.1f)
        : maxAcceleration(maxAcc), maxSpeed(maxSpd),
          targetRadius(tRadius), slowRadius(sRadius), timeToTarget(ttt) {}

    SteeringData getSteering(const Kinematic& character, const sf::Vector2f& targetPosition) {
        SteeringData steering;
        sf::Vector2f direction = targetPosition - character.position;
        float distance = std::sqrt(direction.x * direction.x + direction.y * direction.y);
        if(distance < targetRadius) {
            steering.linear = sf::Vector2f(0,0);
            return steering;
        }
        float desiredSpeed = (distance > slowRadius) ? maxSpeed : maxSpeed * (distance / slowRadius);
        sf::Vector2f desiredVelocity = (direction / distance) * desiredSpeed;
        steering.linear = (desiredVelocity - character.velocity) / timeToTarget;
        float mag = std::sqrt(steering.linear.x * steering.linear.x + steering.linear.y * steering.linear.y);
        if(mag > maxAcceleration)
            steering.linear = (steering.linear / mag) * maxAcceleration;
        steering.angular = 0;
        return steering;
    }
};

// ----- RandomWanderSteering -----
// Chooses a new random wander target when the boid reaches the current one,
// and provides a reset method to force a new target (e.g., after a wall collision).
class RandomWanderSteering : public SteeringBehavior {
public:
    float wanderOffset;   // Fixed distance for each wander step.
    float targetRadius;   // When the boid is within this distance of the wander target, pick a new one.
    
    // We'll use ArriveSteering internally.
    ArriveSteering arrive;
    sf::Vector2f currentTarget; // Current wander target.

    RandomWanderSteering(float offset = 100.f, float tRadius = 15.f,
                         float maxAcc = 600.f, float maxSpd = 200.f,
                         float sRadius = 80.f, float timeToTarget = 0.1f)
        : wanderOffset(offset), targetRadius(tRadius),
          arrive(maxAcc, maxSpd, tRadius, sRadius, timeToTarget)
    {
        std::srand(static_cast<unsigned int>(std::time(nullptr)));
        currentTarget = sf::Vector2f(0, 0); // Will be set on first call.
    }

    // Generate a new random target offset based on the boid's current position.
    sf::Vector2f generateRandomTarget(const Kinematic& character) {
        float angle = static_cast<float>(std::rand()) / RAND_MAX * 360.f;
        sf::Vector2f offset(std::cos(degToRad(angle)), std::sin(degToRad(angle)));
        offset *= wanderOffset;
        return character.position + offset;
    }

    // Force a new wander target.
    void resetTarget(const Kinematic& character) {
        currentTarget = generateRandomTarget(character);
    }

    // Calculate steering toward the current wander target.
    SteeringData calculateSteering(const Kinematic& character, const Kinematic& /*unused*/) override {
        sf::Vector2f diff = currentTarget - character.position;
        float distance = std::sqrt(diff.x * diff.x + diff.y * diff.y);
        if (distance < targetRadius) {
            currentTarget = generateRandomTarget(character);
        }
        return arrive.getSteering(character, currentTarget);
    }
};

int main() {
    sf::RenderWindow window(sf::VideoMode(640,480), "Part 3 Random Wander Demo");
    window.setFramerateLimit(60);

    // Load the boid texture.
    sf::Texture boidTexture;
    if(!boidTexture.loadFromFile("../include/boid-sm.png")){
        std::cerr << "Failed to load boid-sm.png\n";
        return -1;
    }
    sf::Sprite boidSprite;
    boidSprite.setTexture(boidTexture);
    boidSprite.setScale(2.0f, 2.0f);

    sf::FloatRect bounds = boidSprite.getLocalBounds();
    boidSprite.setOrigin(bounds.width/2.f, bounds.height/2.f);

    // Initialize the boid's kinematic state.
    Kinematic character;
    character.position = sf::Vector2f(320,240);
    character.velocity = sf::Vector2f(0,0);
    character.orientation = 0;
    character.rotation = 0;

    // Create our RandomWanderSteering instance.
    RandomWanderSteering wander(150.f, 15.f, 600.f, 200.f, 80.f, 0.1f);
    // Initialize wander target
    wander.resetTarget(character);

    // Set up breadcrumbs.
    const int numCrumbs = 30;
    std::vector<sf::CircleShape> breadcrumbs;
    for (int i = 0; i < numCrumbs; i++) {
        sf::CircleShape c;
        c.setRadius(3.f);
        c.setFillColor(sf::Color::Blue);
        c.setOrigin(3.f, 3.f);
        c.setPosition(-100, -100);
        breadcrumbs.push_back(c);
    }
    int crumbIndex = 0;
    float crumbTimer = 0;
    float crumbDropInterval = 0.2f;

    sf::Clock clock;
    bool collidedWithWall = false;
    while(window.isOpen()){
        sf::Event event;
        while(window.pollEvent(event)){
            if(event.type == sf::Event::Closed)
                window.close();
        }

        float dt = clock.restart().asSeconds();

        // Calculate wander steering.
        SteeringData wanderSteering = wander.calculateSteering(character, character);
        character.velocity += wanderSteering.linear * dt;
        character.position += character.velocity * dt;

        // Always update orientation to face the direction of motion if moving.
        float speed = std::sqrt(character.velocity.x * character.velocity.x + character.velocity.y * character.velocity.y);
        if(speed > 5.f) {
            character.orientation = radToDeg(std::atan2(character.velocity.y, character.velocity.x));
        }

        // Check for collisions with window edges.
        float spriteHalfWidth  = (bounds.width * boidSprite.getScale().x) / 2.f;
        float spriteHalfHeight = (bounds.height * boidSprite.getScale().y) / 2.f;
        collidedWithWall = false;
        if(character.position.x < spriteHalfWidth) {
            character.position.x = spriteHalfWidth;
            collidedWithWall = true;
        } else if(character.position.x > (640.f - spriteHalfWidth)) {
            character.position.x = 640.f - spriteHalfWidth;
            collidedWithWall = true;
        }
        if(character.position.y < spriteHalfHeight) {
            character.position.y = spriteHalfHeight;
            collidedWithWall = true;
        } else if(character.position.y > (480.f - spriteHalfHeight)) {
            character.position.y = 480.f - spriteHalfHeight;
            collidedWithWall = true;
        }

        // If a collision occurred, force a new wander target.
        if(collidedWithWall) {
            wander.resetTarget(character);
            // Optionally, slightly randomize velocity as well:
            character.velocity = sf::Vector2f(0,0);
        }

        // Drop breadcrumbs.
        crumbTimer += dt;
        if(crumbTimer >= crumbDropInterval) {
            crumbTimer = 0;
            breadcrumbs[crumbIndex].setPosition(character.position);
            crumbIndex = (crumbIndex + 1) % numCrumbs;
        }

        boidSprite.setPosition(character.position);
        boidSprite.setRotation(character.orientation);

        window.clear(sf::Color::White);
        for(auto& c : breadcrumbs)
            window.draw(c);
        window.draw(boidSprite);
        window.display();
    }

    return 0;
}