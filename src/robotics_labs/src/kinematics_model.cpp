#include <cmath>
#include <iostream>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Transform.h>

// Structure de vitesse du robot
struct RobotVelocity {
    double v; // vitesse linéaire (m/s)
    double w; // vitesse angulaire (rad/s)
};

// Structure de vitesse des roues
struct WheelVelocity {
    double w_r; // roue droite (rad/s)
    double w_l; // roue gauche (rad/s)
};

class KinematicsModel {
private:
    double r_; // Rayon des roues (m)
    double b_; // Demi-entraxe (m)

public:
    KinematicsModel(double wheel_radius, double half_wheel_base)
        : r_(wheel_radius), b_(half_wheel_base) {}

    // Cinématique directe : Roues -> Robot
    RobotVelocity forwardKinematics(const WheelVelocity& wheel) const {
        RobotVelocity robot;
        // TODO : Calculer la vitesse linéaire (v) et angulaire (w) du robot
        // à partir des vitesses des roues (w_r, w_l), du rayon (r_) et du demi-entraxe (b_)
        robot.v=this->r_*(wheel.w_r +  wheel.w_l)/2.0;
        robot.w=this->r_*(wheel.w_r -  wheel.w_l)/(2.0*this->b_);
        return robot;
    }

    // Cinématique inverse : Robot -> Roues
    WheelVelocity inverseKinematics(const RobotVelocity& robot) const {
        WheelVelocity wheel;
        // TODO : Calculer les vitesses de roues requises (w_r, w_l)
        // pour atteindre la consigne de vitesse du robot (v, w)
        wheel.w_r=(robot.v+this->b_*robot.w)/this->r_;
        wheel.w_l=(robot.v-this->b_*robot.w)/this->r_;
        return wheel;
    }
};
