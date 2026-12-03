#include <memory>
#include <limits>
#include <algorithm>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/laser_scan.hpp"
#include "geometry_msgs/msg/twist.hpp"
#include <cmath>

class ReactiveNode : public rclcpp::Node {
private:
    rclcpp::Subscription<sensor_msgs::msg::LaserScan>::SharedPtr scan_sub_;
    rclcpp::Publisher<geometry_msgs::msg::Twist>::SharedPtr cmd_pub_;

public:
    ReactiveNode() : Node("reactive_node") {
        // TODO 1 : Créer le Publisher sur le topic "/cmd_vel" (Type: geometry_msgs::msg::Twist)
        cmd_pub_ = this->create_publisher<geometry_msgs::msg::Twist>("/cmd_vel", 10);
        // TODO 2 : Créer le Subscriber sur le topic "/scan" (Type: sensor_msgs::msg::LaserScan)
        // Le lier à la fonction de callback scanCallback
        scan_sub_ = this->create_subscription<sensor_msgs::msg::LaserScan>("/scan", 10,
            std::bind(&ReactiveNode::scanCallback, this, std::placeholders::_1));
        
        RCLCPP_INFO(this->get_logger(), "Noeud d'évitement d'obstacles initialisé. En attente du LiDAR...");
    }

private:
    void scanCallback(const sensor_msgs::msg::LaserScan::SharedPtr msg) {
        // Variable pour stocker la distance minimale trouvée
        double min_distance = std::numeric_limits<double>::infinity();

        // TODO 3 : Parcourir le tableau msg->ranges pour trouver la valeur la plus petite
        // Rappel : Ignorer les valeurs inférieures à msg->range_min
        for (size_t i = 0; i < msg->ranges.size(); ++i) {
            double r = msg->ranges[i];
            if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max) continue;
            if (r < min_distance) min_distance = r;
        }
        
        auto twist_msg = geometry_msgs::msg::Twist();

        // TODO 4 (Exercice 2) : Logique d'arrêt d'urgence (Bang-Bang)
        // Si min_distance > 1.0 -> Vitesse lineaire X à 0.2
        // Sinon -> Vitesse lineaire X à 0.0
        if (min_distance > 0.3) twist_msg.linear.x = 0.2;   // voie libre → avance
        else    twist_msg.linear.x = 0.0;   // obstacle  stop net
        // TODO 5 (Exercice 3) : Remplacer par le contrôleur proportionnel
        // v = Kp * (d_min - d_seuil)
        const double Kp = 0.5;        // gain proportionnel
        const double d_seuil = 0.4;   // distance d'arrêt (m)
        const double v_max = 0.2;     // vitesse de croisière (m/s)

        double v = Kp * (min_distance - d_seuil);
        v = std::clamp(v, 0.0, v_max);   // saturation : 0 ≤ v ≤ 0.2

        twist_msg.linear.x = v;
        
        // TODO 6 (Exercice 4) : Modifier cette logique pour l'évitement d'obstacles
        // (Découpage en zones Gauche, Face, Droite et adaptation de la vitesse angulaire Z)
        // Note : les exercices 2 et 3 restent actifs mais sont écrasés par l'exercice 4 ci-dessous

        // Q1 + Q2 : découpage en 3 zones et minimum de chaque zone
        const double limite = 30.0 * M_PI / 180.0;   // 30° → 0,524 rad
        double min_front = std::numeric_limits<double>::infinity();
        double min_right = std::numeric_limits<double>::infinity();
        double min_left  = std::numeric_limits<double>::infinity();

        for (size_t i = 0; i < msg->ranges.size(); ++i) {
            double r = msg->ranges[i];
            if (!std::isfinite(r) || r < msg->range_min || r > msg->range_max) continue;

            double angle = msg->angle_min + i * msg->angle_increment;   // angle du rayon i

            if (angle < -limite)      min_right = std::min(min_right, r);   // zone Droite (-90° à -30°)
            else if (angle > limite)  min_left  = std::min(min_left, r);    // zone Gauche (+30° à +90°)
            else                      min_front = std::min(min_front, r);   // zone Face   (-30° à +30°)
        }

        // Q3 : machine à états
        if (min_front >= 0.5) {
            // Cas A : voie libre
            twist_msg.linear.x = 0.2;
            twist_msg.angular.z = 0.0;
        } else {
            // Cas B : obstacle frontal
            twist_msg.linear.x = 0.0;
            if (min_left > min_right) twist_msg.angular.z = 0.5;    // tourner à gauche
            else                      twist_msg.angular.z = -0.5;   // tourner à droite
        }
        //AFFICHAGE : 
        /*RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 1000,
            "R=%.2f F=%.2f L=%.2f -> v=%.2f w=%.2f",
            min_right, min_front, min_left, twist_msg.linear.x, twist_msg.angular.z);*/

		// TODO 7 (Optionnel) : Ajouter un contrôle proportionnel angulaire pour centrer le robot dans les couloirs.
        
        // TODO : Publier le message twist_msg sur le Publisher
        cmd_pub_->publish(twist_msg);
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<ReactiveNode>());
    rclcpp::shutdown();
    return 0;
}
