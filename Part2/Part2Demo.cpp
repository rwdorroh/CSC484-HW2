#include "../include/SteeringBehaviors.h"
#include <SFML/Graphics.hpp>
#include <iostream>
#include <vector>
#include <cmath>
#include <algorithm>

// ---- ArriveSteering ----
// Uses a target radius (satisfaction) and slow radius (deceleration)
class ArriveSteering {
public:
    float maxAcceleration;
    float maxSpeed;
    float targetRadius;  // Within this radius, the boid is considered to have arrived.
    float slowRadius;    // Inside this radius, deceleration begins.
    float timeToTarget;  // Time over which to achieve the desired velocity.

    ArriveSteering(float maxAcc = 600.f, float maxSpd = 200.f,
                   float tRadius = 10.f, float sRadius = 100.f, float ttt = 0.1f)
        : maxAcceleration(maxAcc), maxSpeed(maxSpd),
          targetRadius(tRadius), slowRadius(sRadius), timeToTarget(ttt) {}

    SteeringData getSteering(const Kinematic& character, const sf::Vector2f& targetPosition) {
        SteeringData steering;
        sf::Vector2f direction = targetPosition - character.position;
        float distance = std::sqrt(direction.x * direction.x + direction.y * direction.y);

        // If within satisfaction radius, no acceleration is needed.
        if (distance < targetRadius) {
            steering.linear = sf::Vector2f(0, 0);
            return steering;
        }

        // Determine desired speed: full speed outside slowRadius; scales down inside.
        float desiredSpeed = (distance > slowRadius) ? maxSpeed : maxSpeed * (distance / slowRadius);
        sf::Vector2f desiredVelocity = (direction / distance) * desiredSpeed;

        // Compute steering acceleration.
        steering.linear = (desiredVelocity - character.velocity) / timeToTarget;

        // Clamp the acceleration.
        float accMag = std::sqrt(steering.linear.x * steering.linear.x + steering.linear.y * steering.linear.y);
        if (accMag > maxAcceleration)
            steering.linear = (steering.linear / accMag) * maxAcceleration;

        return steering;
    }
};

// ---- AlignSteering ----
// Smoothly rotates the boid toward a target orientation.
class AlignSteering {
public:
    float maxAngularAcceleration;
    float maxRotation;   // Maximum angular speed.
    float targetAngle;   // Within this angle, consider aligned.
    float slowAngle;     // Within this angle, begin to decelerate rotation.
    float timeToTarget;  // Time over which to achieve the desired rotation.

    AlignSteering(float maxAngAcc = 10.f, float maxRot = 90.f,
                  float tAngle = 1.f, float sAngle = 30.f, float ttt = 0.1f)
        : maxAngularAcceleration(maxAngAcc), maxRotation(maxRot),
          targetAngle(tAngle), slowAngle(sAngle), timeToTarget(ttt) {}

    SteeringData getSteering(const Kinematic& character, float targetOrientation) {
        SteeringData steering;
        float rotation = targetOrientation - character.orientation;
        // Normalize the rotation to the range [-180, 180]
        while(rotation > 180.f) rotation -= 360.f;
        while(rotation < -180.f) rotation += 360.f;

        float rotationSize = std::abs(rotation);
        if (rotationSize < targetAngle) {
            steering.angular = 0;
            return steering;
        }

        float desiredRotation = (rotationSize > slowAngle) ? maxRotation : maxRotation * (rotationSize / slowAngle);
        desiredRotation *= (rotation < 0 ? -1.f : 1.f);

        steering.angular = (desiredRotation - character.rotation) / timeToTarget;
        if (std::abs(steering.angular) > maxAngularAcceleration)
            steering.angular = (steering.angular > 0 ? maxAngularAcceleration : -maxAngularAcceleration);

        return steering;
    }
};

// ---- Breadcrumbs ----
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
    sf::RenderWindow window(sf::VideoMode(640,480), "Part 2 Arrive and Align Demo");
    window.setFramerateLimit(60);

    // Load boid texture.
    sf::Texture boidTexture;
    if (!boidTexture.loadFromFile("../include/boid-sm.png")) {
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

    // The target position is updated on mouse click.
    sf::Vector2f targetPosition = character.position;

    // Create Arrive and Align steering behaviors.
    ArriveSteering arrive(600.f, 200.f, 10.f, 100.f, 0.1f); // targetRadius set to 10 to stop oscillation.
    AlignSteering align(10.f, 90.f, 1.f, 30.f, 0.1f);

    // Set up breadcrumbs.
    const int numCrumbs = 20;
    std::vector<crumb> breadcrumbs;
    for (int i = 0; i < numCrumbs; i++) {
        breadcrumbs.push_back(crumb(i));
    }
    int crumbIndex = 0;
    float crumbTimer = 0;
    float crumbDropInterval = 0.2f; // Drop a crumb every 0.2 seconds.

    sf::Clock clock;
    while (window.isOpen()) {
        sf::Event event;
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed)
                window.close();
            // On left-click, update target.
            if (event.type == sf::Event::MouseButtonPressed &&
                event.mouseButton.button == sf::Mouse::Left) {
                targetPosition = sf::Vector2f(event.mouseButton.x, event.mouseButton.y);
            }
        }

        float dt = clock.restart().asSeconds();

        // ----- ARRIVE ----- //
        SteeringData arriveSteering = arrive.getSteering(character, targetPosition);
        // If the boid is within the target radius, consider it arrived and zero velocity.
        sf::Vector2f direction = targetPosition - character.position;
        float distance = std::sqrt(direction.x * direction.x + direction.y * direction.y);
        if (distance < arrive.targetRadius) {
            character.velocity = sf::Vector2f(0,0);
        } else {
            character.velocity += arriveSteering.linear * dt;
        }
        character.position += character.velocity * dt;

        // ----- ALIGN ----- //
        // Update desired orientation to face the velocity direction if moving.
        float speed = std::sqrt(character.velocity.x * character.velocity.x + character.velocity.y * character.velocity.y);
        float desiredOrientation = character.orientation;
        if (speed > 5.f)
            desiredOrientation = radToDeg(std::atan2(character.velocity.y, character.velocity.x));
        SteeringData alignSteering = align.getSteering(character, desiredOrientation);
        character.rotation += alignSteering.angular * dt;
        character.orientation += character.rotation * dt;
        character.rotation *= 0.95f; // Damping for smoother rotation.

        // Always update alignment to face direction of motion.
        if (speed > 5.f) {
            character.orientation = radToDeg(std::atan2(character.velocity.y, character.velocity.x));
        }

        // Bounce off window edges.
        float spriteHalfWidth  = (bounds.width * boidSprite.getScale().x) / 2.f;
        float spriteHalfHeight = (bounds.height * boidSprite.getScale().y) / 2.f;
        if (character.position.x < spriteHalfWidth) {
            character.position.x = spriteHalfWidth;
            character.velocity.x = -character.velocity.x;
        } else if (character.position.x > (640.f - spriteHalfWidth)) {
            character.position.x = 640.f - spriteHalfWidth;
            character.velocity.x = -character.velocity.x;
        }
        if (character.position.y < spriteHalfHeight) {
            character.position.y = spriteHalfHeight;
            character.velocity.y = -character.velocity.y;
        } else if (character.position.y > (480.f - spriteHalfHeight)) {
            character.position.y = 480.f - spriteHalfHeight;
            character.velocity.y = -character.velocity.y;
        }

        // ----- BREADCRUMBS ----- //
        crumbTimer += dt;
        if (crumbTimer >= crumbDropInterval) {
            crumbTimer = 0;
            breadcrumbs[crumbIndex].drop(character.position);
            crumbIndex = (crumbIndex + 1) % numCrumbs;
        }

        boidSprite.setPosition(character.position);
        boidSprite.setRotation(character.orientation);

        window.clear(sf::Color::White);
        for (auto& c : breadcrumbs)
            c.draw(&window);
        window.draw(boidSprite);
        window.display();
    }

    return 0;
}