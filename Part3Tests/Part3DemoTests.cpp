#include "../include/SteeringBehaviors.h"  
#include <SFML/Graphics.hpp>
#include <iostream>
#include <vector>
#include <cmath>
#include <cstdlib>
#include <ctime>

// Helper function: Convert degrees to a unit vector.
sf::Vector2f vectorFromAngle(float angleDeg) {
    float angleRad = degToRad(angleDeg);
    return sf::Vector2f(std::cos(angleRad), std::sin(angleRad));
}

// Helper function: Random binomial. Returns a float roughly in the range [-1, 1].
float randBinomial() {
    return static_cast<float>(rand()) / RAND_MAX - static_cast<float>(rand()) / RAND_MAX;
}

// ----- ArriveSteering -----
// (Reusing ArriveSteering implementation from Part 2)
class ArriveSteering {
public:
    float maxAcceleration;
    float maxSpeed;
    float targetRadius;  // Satisfaction radius.
    float slowRadius;    // Deceleration radius.
    float timeToTarget;

    ArriveSteering(float maxAcc = 600.f, float maxSpd = 200.f,
                   float tRadius = 10.f, float sRadius = 100.f, float ttt = 0.1f)
        : maxAcceleration(maxAcc), maxSpeed(maxSpd),
          targetRadius(tRadius), slowRadius(sRadius), timeToTarget(ttt) {}

    SteeringData getSteering(const Kinematic& character, const sf::Vector2f& targetPosition) {
        SteeringData steering;
        sf::Vector2f direction = targetPosition - character.position;
        float distance = std::sqrt(direction.x * direction.x + direction.y * direction.y);

        if(distance < targetRadius) {
            steering.linear = sf::Vector2f(0, 0);
            return steering;
        }

        float desiredSpeed = (distance > slowRadius) ? maxSpeed : maxSpeed * (distance / slowRadius);
        sf::Vector2f desiredVelocity = (direction / distance) * desiredSpeed;

        steering.linear = (desiredVelocity - character.velocity) / timeToTarget;
        float mag = std::sqrt(steering.linear.x * steering.linear.x + steering.linear.y * steering.linear.y);
        if(mag > maxAcceleration)
            steering.linear = (steering.linear / mag) * maxAcceleration;
        return steering;
    }
};

// ----- WanderSteering -----
// Implements the wander algorithm using two methods for updating orientation.
class WanderSteering : public SteeringBehavior {
public:
    float wanderOrientation;  // Persistent wander orientation (in degrees).
    float wanderRate;         // How fast the wander orientation can change.
    float wanderOffset;       // How far in front of the boid the wander circle is.
    float wanderRadius;       // Radius of the wander circle.
    bool useAccumulated;      // If true, use accumulated wander orientation; if false, use instantaneous noise.
    
    // An ArriveSteering instance is used to generate the final steering output.
    ArriveSteering arrive;

    WanderSteering(float wRate = 5.f, float wOffset = 50.f, float wRadius = 30.f,
                   bool accumulated = true,
                   float arriveMaxAcc = 600.f, float arriveMaxSpd = 200.f,
                   float arriveTargetRad = 10.f, float arriveSlowRad = 100.f, float arriveTime = 0.1f)
        : wanderOrientation(0),
          wanderRate(wRate),
          wanderOffset(wOffset),
          wanderRadius(wRadius),
          useAccumulated(accumulated),
          arrive(arriveMaxAcc, arriveMaxSpd, arriveTargetRad, arriveSlowRad, arriveTime)
    {
        // Seed the random generator.
        std::srand(static_cast<unsigned int>(std::time(nullptr)));
    }

    // The WanderSteering behavior ignores the 'target' parameter.
    SteeringData calculateSteering(const Kinematic& character, const Kinematic& /*unused*/) override {
        // Update wander orientation.
        float deltaWander;
        if (useAccumulated) {
            // Method 1: Accumulated wander orientation.
            deltaWander = randBinomial() * wanderRate;
            wanderOrientation += deltaWander;
        } else {
            // Method 2: Instantaneous random noise (no accumulation).
            deltaWander = randBinomial() * wanderRate;
            wanderOrientation = deltaWander;
        }

        // Compute the target orientation by adding the wander orientation to the boid's current orientation.
        float targetOrientation = character.orientation + wanderOrientation;

        // Compute the center of the wander circle.
        sf::Vector2f circleCenter = character.position + vectorFromAngle(character.orientation) * wanderOffset;
        // Compute the target position on the wander circle.
        sf::Vector2f targetPosition = circleCenter + vectorFromAngle(targetOrientation) * wanderRadius;

        // Use Arrive behavior to compute steering toward the computed target position.
        return arrive.getSteering(character, targetPosition);
    }
};

// ----- Breadcrumbs (reuse from Part 2) -----
class crumb : public sf::CircleShape {
public:
    crumb(int id) {
        this->id = id;
        this->setRadius(5.f);
        this->setFillColor(sf::Color(0, 0, 255, 255));
        this->setPosition(-100, -100);
    }
    void draw(sf::RenderWindow* window) { window->draw(*this); }
    void drop(sf::Vector2f pos) { this->setPosition(pos); }
private:
    int id;
};

int main() {
    sf::RenderWindow window(sf::VideoMode(640,480), "Part 3 Wander Tests Demo");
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
    boidSprite.setOrigin(bounds.width / 2.f, bounds.height / 2.f);

    // Initialize boid's kinematic state.
    Kinematic character;
    character.position = sf::Vector2f(320,240);
    character.velocity = sf::Vector2f(0,0);
    character.orientation = 0;
    character.rotation = 0;

    // Create a WanderSteering instance.
    // Switch the last parameter to true or false to switch between accumulated and instantaneous methods.
    WanderSteering wander(3.0f, 30.0f, 10.0f, true);  // Using accumulated wander.


    // Set up breadcrumbs.
    const int numCrumbs = 30;
    std::vector<crumb> breadcrumbs;
    for (int i = 0; i < numCrumbs; i++) {
        breadcrumbs.push_back(crumb(i));
    }
    int crumbIndex = 0;
    float crumbTimer = 0;
    float crumbDropInterval = 0.2f;

    sf::Clock clock;
    while(window.isOpen()){
        sf::Event event;
        while(window.pollEvent(event)){
            if(event.type == sf::Event::Closed)
                window.close();
        }

        float dt = clock.restart().asSeconds();

        // Compute the wander steering.
        SteeringData wanderSteering = wander.calculateSteering(character, character); // The second parameter is unused.
        character.velocity += wanderSteering.linear * dt;
        character.position += character.velocity * dt;

        // Update orientation to face the direction of motion (if moving).
        float speed = std::sqrt(character.velocity.x * character.velocity.x + character.velocity.y * character.velocity.y);
        if (speed > 5.f) {
            character.orientation = radToDeg(std::atan2(character.velocity.y, character.velocity.x));
        }

        // Bounce off window edges.
        float spriteHalfWidth  = (bounds.width * boidSprite.getScale().x) / 2.f;
        float spriteHalfHeight = (bounds.height * boidSprite.getScale().y) / 2.f;
        if (character.position.x < spriteHalfWidth) {
            character.position.x = spriteHalfWidth;
            character.velocity.x = -character.velocity.x;
        } else if (character.position.x > 640 - spriteHalfWidth) {
            character.position.x = 640 - spriteHalfWidth;
            character.velocity.x = -character.velocity.x;
        }
        if (character.position.y < spriteHalfHeight) {
            character.position.y = spriteHalfHeight;
            character.velocity.y = -character.velocity.y;
        } else if (character.position.y > 480 - spriteHalfHeight) {
            character.position.y = 480 - spriteHalfHeight;
            character.velocity.y = -character.velocity.y;
        }

        // Drop breadcrumbs.
        crumbTimer += dt;
        if(crumbTimer >= crumbDropInterval) {
            crumbTimer = 0;
            breadcrumbs[crumbIndex].drop(character.position);
            crumbIndex = (crumbIndex + 1) % numCrumbs;
        }

        boidSprite.setPosition(character.position);
        boidSprite.setRotation(character.orientation);

        window.clear(sf::Color::White);
        for(auto& c : breadcrumbs)
            c.draw(&window);
        window.draw(boidSprite);
        window.display();
    }

    return 0;
}