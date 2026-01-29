#include "../include/SteeringBehaviors.h"  // Contains Kinematic, SteeringData, radToDeg(), degToRad(), etc.
#include <SFML/Graphics.hpp>
#include <vector>
#include <cmath>
#include <iostream>
#include <cstdlib>

// Structure to encapsulate a boid's state, sprite, and breadcrumbs.
struct Boid {
    Kinematic kinematic;           // Position, velocity, orientation, etc.
    sf::Sprite sprite;             // Visual representation.
    std::vector<sf::CircleShape> breadcrumbs; // Path markers.
    int breadcrumbIndex;           // Current index for breadcrumbs.
    float breadcrumbTimer;         // Timer for dropping breadcrumbs.
    float desiredSpeed;            // The constant speed the boid should maintain.
};

// Separation function using an inverse law for very small distances.
sf::Vector2f computeSeparation(const Boid& boid, const std::vector<Boid>& flock, float desiredSeparation) {
    sf::Vector2f force(0.f, 0.f);
    int count = 0;
    
    for (const auto& other : flock) {
        if (&boid == &other)
            continue;
        sf::Vector2f diff = boid.kinematic.position - other.kinematic.position;
        float d = std::sqrt(diff.x * diff.x + diff.y * diff.y);
        if (d > 0 && d < desiredSeparation) {
            // Use an inverse function to compute a strong repulsion when very close.
            float repulsion = (desiredSeparation / d) - 1.0f; // Increases rapidly as d decreases.
            // Also, consider the direction (normalized difference).
            sf::Vector2f diffNorm = diff / d;
            force += diffNorm * repulsion;
            count++;
        }
    }
    if (count > 0)
        force /= static_cast<float>(count);
    return force;
}

// Computes an alignment force steering a boid toward the average velocity of its neighbors.
sf::Vector2f computeAlignment(const Boid& boid, const std::vector<Boid>& flock, float neighborRadius) {
    sf::Vector2f avgVel(0.f, 0.f);
    int count = 0;
    for (const auto& other : flock) {
        if (&boid == &other)
            continue;
        sf::Vector2f diff = other.kinematic.position - boid.kinematic.position;
        float d = std::sqrt(diff.x * diff.x + diff.y * diff.y);
        if (d < neighborRadius) {
            avgVel += other.kinematic.velocity;
            count++;
        }
    }
    if (count > 0) {
        avgVel /= static_cast<float>(count);
        return avgVel - boid.kinematic.velocity;
    }
    return sf::Vector2f(0.f, 0.f);
}

// Computes a cohesion force steering a boid toward the center of mass of its neighbors.
sf::Vector2f computeCohesion(const Boid& boid, const std::vector<Boid>& flock, float neighborRadius) {
    sf::Vector2f center(0.f, 0.f);
    int count = 0;
    for (const auto& other : flock) {
        if (&boid == &other)
            continue;
        sf::Vector2f diff = other.kinematic.position - boid.kinematic.position;
        float d = std::sqrt(diff.x * diff.x + diff.y * diff.y);
        if (d < neighborRadius) {
            center += other.kinematic.position;
            count++;
        }
    }
    if (count > 0) {
        center /= static_cast<float>(count);
        return center - boid.kinematic.position;
    }
    return sf::Vector2f(0.f, 0.f);
}

int main() {
    sf::RenderWindow window(sf::VideoMode(800, 600), "Part 4 Flocking Demo");
    window.setFramerateLimit(60);

    // Load boid texture.
    sf::Texture boidTexture;
    if (!boidTexture.loadFromFile("../include/boid-sm.png")) {
        std::cerr << "Failed to load boid-sm.png\n";
        return -1;
    }

    // Set up the flock.
    const int numBoids = 20;
    std::vector<Boid> flock;
    for (int i = 0; i < numBoids; i++) {
        Boid b;
        b.kinematic.position = sf::Vector2f(rand() % 800, rand() % 600);
        b.kinematic.velocity = sf::Vector2f(((rand() % 100) / 50.f - 1.f) * 50,
                                             ((rand() % 100) / 50.f - 1.f) * 50);
        b.kinematic.orientation = 0;
        b.kinematic.rotation = 0;
        b.sprite.setTexture(boidTexture);
        sf::FloatRect spriteBounds = b.sprite.getLocalBounds();
        b.sprite.setOrigin(spriteBounds.width / 2.f, spriteBounds.height / 2.f);
        // Scale the sprite to 1.5×.
        b.sprite.setScale(1.5f, 1.5f);
        b.desiredSpeed = 150.f;

        // Set up breadcrumbs for visualization.
        const int numCrumbs = 10;
        for (int j = 0; j < numCrumbs; j++) {
            sf::CircleShape crumb;
            crumb.setRadius(2.f);
            crumb.setFillColor(sf::Color::Blue);
            crumb.setOrigin(2.f, 2.f);
            crumb.setPosition(-100, -100);
            b.breadcrumbs.push_back(crumb);
        }
        b.breadcrumbIndex = 0;
        b.breadcrumbTimer = 0;
        flock.push_back(b);
    }

    // Flocking parameters.
    float desiredSeparation = 60.f; // Minimum distance boids try to keep.
    float neighborRadius = 75.f;    // Radius within which boids are considered neighbors.
    // Weights for blending forces.
    float separationWeight = 75.0f;  // Increase separation weight to enforce collision avoidance.
    float alignmentWeight = 0.7f;
    float cohesionWeight = 0.7f;

    sf::Clock clock;
    while (window.isOpen()) {
        sf::Event event;
        while (window.pollEvent(event)) {
            if (event.type == sf::Event::Closed)
                window.close();
        }
        float dt = clock.restart().asSeconds();

        // For each boid, compute the three steering forces.
        for (int i = 0; i < flock.size(); i++) {
            Boid& b = flock[i];
            sf::Vector2f sep = computeSeparation(b, flock, desiredSeparation);
            sf::Vector2f ali = computeAlignment(b, flock, neighborRadius);
            sf::Vector2f coh = computeCohesion(b, flock, neighborRadius);

            // Blend the forces.
            sf::Vector2f steering = separationWeight * sep +
                                      alignmentWeight * ali +
                                      cohesionWeight * coh;

            // Update velocity.
            b.kinematic.velocity += steering * dt;
            // Maintain constant speed.
            float speed = std::sqrt(b.kinematic.velocity.x * b.kinematic.velocity.x +
                                    b.kinematic.velocity.y * b.kinematic.velocity.y);
            if (speed > 0.001f) {
                b.kinematic.velocity = (b.kinematic.velocity / speed) * b.desiredSpeed;
            } else {
                b.kinematic.velocity = sf::Vector2f(b.desiredSpeed, 0);
            }
            // Update position.
            b.kinematic.position += b.kinematic.velocity * dt;

            // Update orientation to face the direction of motion.
            if (b.desiredSpeed > 0)
                b.kinematic.orientation = radToDeg(std::atan2(b.kinematic.velocity.y, b.kinematic.velocity.x));

            // Bounce off window edges.
            float spriteHalfWidth  = (b.sprite.getLocalBounds().width * b.sprite.getScale().x) / 2.f;
            float spriteHalfHeight = (b.sprite.getLocalBounds().height * b.sprite.getScale().y) / 2.f;
            if (b.kinematic.position.x < spriteHalfWidth) {
                b.kinematic.position.x = spriteHalfWidth;
                b.kinematic.velocity.x = std::abs(b.kinematic.velocity.x);
            } else if (b.kinematic.position.x > 800 - spriteHalfWidth) {
                b.kinematic.position.x = 800 - spriteHalfWidth;
                b.kinematic.velocity.x = -std::abs(b.kinematic.velocity.x);
            }
            if (b.kinematic.position.y < spriteHalfHeight) {
                b.kinematic.position.y = spriteHalfHeight;
                b.kinematic.velocity.y = std::abs(b.kinematic.velocity.y);
            } else if (b.kinematic.position.y > 600 - spriteHalfHeight) {
                b.kinematic.position.y = 600 - spriteHalfHeight;
                b.kinematic.velocity.y = -std::abs(b.kinematic.velocity.y);
            }

            // Update sprite.
            b.sprite.setPosition(b.kinematic.position);
            b.sprite.setRotation(b.kinematic.orientation);

            // Update breadcrumbs.
            b.breadcrumbTimer += dt;
            if (b.breadcrumbTimer >= 0.2f) {
                b.breadcrumbTimer = 0;
                b.breadcrumbs[b.breadcrumbIndex].setPosition(b.kinematic.position);
                b.breadcrumbIndex = (b.breadcrumbIndex + 1) % b.breadcrumbs.size();
            }
        }

        window.clear(sf::Color::White);
        for (const auto& boid : flock) {
            for (const auto& crumb : boid.breadcrumbs)
                window.draw(crumb);
            window.draw(boid.sprite);
        }
        window.display();
    }

    return 0;
}
