#ifndef STEERING_BEHAVIORS_H
#define STEERING_BEHAVIORS_H

#include <SFML/Graphics.hpp>
#include <cmath>
#include <algorithm>

// Helper functions for converting between radians and degrees.
float radToDeg(float rad) {
    return rad * 180.f / static_cast<float>(M_PI);
}
float degToRad(float deg) {
    return deg * static_cast<float>(M_PI) / 180.f;
}

// Kinematic data structure holds an agent's state.
struct Kinematic {
    sf::Vector2f position;
    float orientation;     // In degrees.
    sf::Vector2f velocity;
    float rotation;        // Angular velocity in degrees per second.
};

// SteeringData holds the computed accelerations.
struct SteeringData {
    sf::Vector2f linear;   // Linear acceleration.
    float angular;         // Angular acceleration.
};

// Pure virtual base class for steering behaviors.
class SteeringBehavior {
public:
    // Given a character and target kinematic state, compute the necessary acceleration.
    virtual SteeringData calculateSteering(const Kinematic& character, const Kinematic& target) = 0;
    virtual ~SteeringBehavior() {}
};

// ----- 1. Position Matching -----
// Generates a linear acceleration to move the character toward the target's position.
class PositionMatchingSteering : public SteeringBehavior {
public:
    float maxAcceleration;
    PositionMatchingSteering(float maxAcc = 100.f) : maxAcceleration(maxAcc) {}
    
    SteeringData calculateSteering(const Kinematic& character, const Kinematic& target) override {
        SteeringData steering;
        sf::Vector2f direction = target.position - character.position;
        float distance = std::sqrt(direction.x * direction.x + direction.y * direction.y);
        if (distance > 0) {
            // Normalize and scale.
            steering.linear = (direction / distance) * maxAcceleration;
        } else {
            steering.linear = sf::Vector2f(0, 0);
        }
        steering.angular = 0;
        return steering;
    }
};

// ----- 2. Orientation Matching -----
// Computes an angular acceleration to match the character's orientation to the target.
class OrientationMatchingSteering : public SteeringBehavior {
public:
    float maxAngularAcceleration;
    OrientationMatchingSteering(float maxAngAcc = 10.f) : maxAngularAcceleration(maxAngAcc) {}
    
    SteeringData calculateSteering(const Kinematic& character, const Kinematic& target) override {
        SteeringData steering;
        float angleDiff = target.orientation - character.orientation;
        // Normalize the angle to the range [-180, 180].
        while(angleDiff > 180.f)  angleDiff -= 360.f;
        while(angleDiff < -180.f) angleDiff += 360.f;
        // Clamp the angular acceleration.
        steering.angular = std::max(-maxAngularAcceleration, std::min(maxAngularAcceleration, angleDiff));
        steering.linear = sf::Vector2f(0, 0);
        return steering;
    }
};

// ----- 3. Velocity Matching -----
// Computes the velocity difference, normalizes it, and then scales by a fixed maxAcceleration.
// This results in a constant acceleration magnitude when the error is nonzero.
class VelocityMatchingSteering : public SteeringBehavior {
public:
    float maxAcceleration;  // Fixed magnitude for acceleration.

    VelocityMatchingSteering(float maxAcc = 100.f)
        : maxAcceleration(maxAcc) {}

    SteeringData calculateSteering(const Kinematic& character, const Kinematic& target) override {
        SteeringData steering;
        sf::Vector2f velocityDiff = target.velocity - character.velocity;
        float mag = std::sqrt(velocityDiff.x * velocityDiff.x + velocityDiff.y * velocityDiff.y);
        if (mag > 0) {
            // Normalize and then multiply by maxAcceleration.
            steering.linear = (velocityDiff / mag) * maxAcceleration;
        } else {
            steering.linear = sf::Vector2f(0, 0);
        }
        steering.angular = 0;
        return steering;
    }
};

// ----- 4. Rotation Matching -----
// Generates angular acceleration so that the character's rotation matches the target's rotation.
class RotationMatchingSteering : public SteeringBehavior {
public:
    float maxAngularAcceleration;
    RotationMatchingSteering(float maxAngAcc = 5.f) : maxAngularAcceleration(maxAngAcc) {}
    
    SteeringData calculateSteering(const Kinematic& character, const Kinematic& target) override {
        SteeringData steering;
        float rotationDiff = target.rotation - character.rotation;
        steering.angular = std::max(-maxAngularAcceleration, std::min(maxAngularAcceleration, rotationDiff));
        steering.linear = sf::Vector2f(0, 0);
        return steering;
    }
};

#endif // STEERING_BEHAVIORS_H