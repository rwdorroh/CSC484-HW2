#include "../include/SteeringBehaviors.h"
#include <SFML/Graphics.hpp>
#include <iostream>
#include <cmath>

int main() {
    // Create a 640 x 480 window.
    sf::RenderWindow window(sf::VideoMode(640, 480), "Part 1 Velociity Matching Demo");
    window.setFramerateLimit(60);

    // Load the boid texture.
    sf::Texture boidTexture;
    if (!boidTexture.loadFromFile("../include/boid-sm.png")) {
        std::cerr << "Failed to load boid-sm.png\n";
        return -1;
    }

    // Create a sprite using the loaded texture.
    sf::Sprite boidSprite;
    boidSprite.setTexture(boidTexture);

    // Optionally, scale the sprite if needed.
    boidSprite.setScale(2.0f, 2.0f);

    // Center the sprite's origin for proper rotation.
    sf::FloatRect spriteBounds = boidSprite.getLocalBounds();
    boidSprite.setOrigin(spriteBounds.width / 2.f, spriteBounds.height / 2.f);

    // Pre-compute half dimensions for boundary checks.
    float halfWidth  = (spriteBounds.width  * boidSprite.getScale().x) / 2.f;
    float halfHeight = (spriteBounds.height * boidSprite.getScale().y) / 2.f;

    // Character kinematic: starting in the center of the window.
    Kinematic character;
    character.position    = sf::Vector2f(320, 240); // center of 640x480
    character.velocity    = sf::Vector2f(0, 0);
    character.orientation = 0;
    character.rotation    = 0;

    // Target kinematic will be based on the mouse pointer.
    Kinematic target;
    target.position    = sf::Vector2f(0, 0);
    target.velocity    = sf::Vector2f(0, 0);
    target.orientation = 0;
    target.rotation    = 0;

    // Create our normalized velocity matching behavior.
    // Here, maxAcceleration is constant. No matter the error, the acceleration magnitude is fixed.
    VelocityMatchingSteering velocityMatch(600.0f);

    sf::Clock clock;
    sf::Vector2i prevMousePos = sf::Mouse::getPosition(window);

    while (window.isOpen()) {
        sf::Event event;
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed)
                window.close();
        }

        float deltaTime = clock.restart().asSeconds();
        if (deltaTime <= 0) deltaTime = 0.016f;

        // Compute mouse velocity.
        sf::Vector2i currentMousePos = sf::Mouse::getPosition(window);
        sf::Vector2f mousePosition(
            static_cast<float>(currentMousePos.x),
            static_cast<float>(currentMousePos.y)
        );
        target.position = mousePosition;
        sf::Vector2f mouseVelocity(
            (currentMousePos.x - prevMousePos.x) / deltaTime,
            (currentMousePos.y - prevMousePos.y) / deltaTime
        );
        target.velocity = mouseVelocity;
        prevMousePos = currentMousePos;

        // Calculate the steering using the normalized velocity matching behavior.
        SteeringData velSteering = velocityMatch.calculateSteering(character, target);

        // Update character's velocity and position.
        character.velocity += velSteering.linear * deltaTime;
        character.position += character.velocity * deltaTime;

        // Bounce off the walls

        // Left boundary.
        if (character.position.x < halfWidth) {
            character.position.x = halfWidth;
            character.velocity.x = -character.velocity.x;
        }
        // Right boundary.
        else if (character.position.x > (640.f - halfWidth)) {
            character.position.x = 640.f - halfWidth;
            character.velocity.x = -character.velocity.x;
        }
        // Top boundary.
        if (character.position.y < halfHeight) {
            character.position.y = halfHeight;
            character.velocity.y = -character.velocity.y;
        }
        // Bottom boundary.
        else if (character.position.y > (480.f - halfHeight)) {
            character.position.y = 480.f - halfHeight;
            character.velocity.y = -character.velocity.y;
        }

        // Align the sprite with the direction of motion if the speed is significant.
        float speed = std::sqrt(character.velocity.x * character.velocity.x +
                                character.velocity.y * character.velocity.y);
        if (speed > 5.0f) {
            character.orientation = radToDeg(std::atan2(character.velocity.y, character.velocity.x));
        }

        boidSprite.setPosition(character.position);
        boidSprite.setRotation(character.orientation);

        // Render.
        window.clear(sf::Color::White);
        window.draw(boidSprite);
        window.display();
    }

    return 0;
}