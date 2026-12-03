#include <chrono>
#include <memory>
#include <cmath>
#include <string>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "sensor_msgs/msg/joint_state.hpp"
#include "geometry_msgs/msg/transform_stamped.hpp"
#include "tf2_ros/transform_broadcaster.h"
#include "tf2/LinearMath/Quaternion.h"
#include "kinematics_model.cpp"

using namespace std::chrono_literals;

class OdometryNode : public rclcpp::Node {
private:
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr odom_pub_;
    std::unique_ptr<tf2_ros::TransformBroadcaster> tf_broadcaster_;
    rclcpp::TimerBase::SharedPtr timer_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_sub_;
    // TODO (Exercice 3) : Instancier le modèle cinématique du TurtbleBot 4 avec les paramètres donnés dans le sujet.
    KinematicsModel kinematics_{0.036, 0.1165}; // rayon : (r=0.036) ; demi-voie (b=0.1165)
    // État du robot
    double x_{0.0};
    double y_{0.0};
    double theta_{0.0};
    
    // Consignes de vitesse fictives (pour simulation exercice 2)
    // -> remplacées par les vitesses réelles dès que /joint_states est reçu
    double v_{0.5}; // m/s
    double w_{0.1}; // rad/s

    rclcpp::Time last_time_;
    bool first_message_{true};

public:
    OdometryNode() : Node("odometry_node") {
        odom_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("odom", 10);
        tf_broadcaster_ = std::make_unique<tf2_ros::TransformBroadcaster>(*this);
        last_time_ = this->now();

        // Timer : intégration + publication à 20 Hz (Exercice 3)
        // Exercice 4 : ligne commentée pour éviter les conflits avec le subscriber
        // timer_ = this->create_wall_timer(50ms, std::bind(&OdometryNode::updateOdometry, this));
        // TODO (Exercice 4) : Créer le subscriber sur le topic "/joint_states"
        // Lié à la fonction callback jointCallback
        // Subscriber : lecture des encodeurs -> mise à jour de v_ et w_
        joint_sub_ = this->create_subscription<sensor_msgs::msg::JointState>("/joint_states", 10,
        std::bind(&OdometryNode::jointCallback, this, std::placeholders::_1));
    }

private:
    // Timer : intègre la pose avec les vitesses courantes (v_, w_) et publie
    void updateOdometry() {
        rclcpp::Time current_time = this->now();
        // TODO (Exercice 3) : Calculer dt en secondes à partir de current_time et last_time_
        double dt = (current_time - last_time_).seconds();
        last_time_ = current_time;

        // TODO (Exercice 3) : Intégration d'Euler pour x_, y_ et theta_
        this->x_=this->x_+this->v_*std::cos(this->theta_)*dt;
        this->y_=this->y_+this->v_*std::sin(this->theta_)*dt;
        this->theta_=this->theta_+this->w_*dt;
        // TODO (Exercice 3) : Créer et configurer le quaternion tf2::Quaternion à partir de theta_
        tf2::Quaternion q;
        q.setRPY(0, 0, this->theta_);
        // TODO (Exercice 3) : Remplir et publier le message nav_msgs::msg::Odometry sur odom_pub_
        // Penser à configurer : header.stamp, header.frame_id ("odom"), child_frame_id ("base_link")
       
        nav_msgs::msg::Odometry odom;
        odom.header.stamp = current_time;
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base_link";
        // Remplir pose.pose.position et pose.pose.orientation
        odom.pose.pose.position.x = this->x_;
        odom.pose.pose.position.y = this->y_;
        odom.pose.pose.position.z = 0.0;
        odom.pose.pose.orientation = tf2::toMsg(q);
        odom.twist.twist.linear.x = this->v_;
        odom.twist.twist.angular.z = this->w_;
        odom_pub_->publish(odom);


        // TODO (Exercice 3) : Remplir et envoyer la transformation TF geometry_msgs::msg::TransformStamped
        
        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = current_time;
        t.header.frame_id = "odom";
        t.child_frame_id = "base_link";
 
        t.transform.translation.x = this->x_;
        t.transform.translation.y = this->y_;
        t.transform.translation.z = 0.0;

        t.transform.rotation = tf2::toMsg(q);
        // via tf_broadcaster_->sendTransform(...)
        tf_broadcaster_->sendTransform(t);
    }

    // Subscriber : lit les encodeurs, calcule v_ et w_, intègre la pose et publie
    void jointCallback(const sensor_msgs::msg::JointState::SharedPtr msg) {
        // TODO (Exercice 4) : Parcourir msg->name et extraire de manière sécurisée w_l et w_r
        // en vérifiant la taille de msg->velocity.
        double w_l = 0.0;
        double w_r = 0.0;
        bool found_l = false;
        bool found_r = false;
        for (size_t i = 0; i < msg->name.size(); ++i) {
            if (i >= msg->velocity.size()) {
                break; // pas de vitesse pour cet indice
            }
            if (msg->name[i] == "wheel_left_joint") {
                w_l = msg->velocity[i];
                found_l = true;
            } else if (msg->name[i] == "wheel_right_joint") {
                w_r = msg->velocity[i];
                found_r = true;
            }
        }
        if (!found_l || !found_r) {
            return; // message ignoré : aucune vitesse de roue trouvée
        }

        // Synchronisation du temps : dt calculé à partir du timestamp du message
        rclcpp::Time current_time = msg->header.stamp;
        if (first_message_) {
            last_time_ = current_time;
            first_message_ = false;
            return;
        }
        double dt = (current_time - last_time_).seconds();
        last_time_ = current_time;

        // TODO (Exercice 4) : Passer les vitesses des roues à kinematics_.forwardKinematics(...)
        // pour obtenir les vitesses linéaire (v) et angulaire (w) du robot.
        WheelVelocity wheel;
        wheel.w_r = w_r;
        wheel.w_l = w_l;
        RobotVelocity robot = kinematics_.forwardKinematics(wheel);
        this->v_ = robot.v;
        this->w_ = robot.w;

        // TODO (Exercice 4) : Mettre à jour la pose (x_, y_, theta_) par intégration d'Euler.
        this->x_=this->x_+this->v_*std::cos(this->theta_)*dt;
        this->y_=this->y_+this->v_*std::sin(this->theta_)*dt;
        this->theta_=this->theta_+this->w_*dt;

        // TODO (Exercice 4) : Publier le message nav_msgs::msg::Odometry et la transformation TF.
        tf2::Quaternion q;
        q.setRPY(0, 0, this->theta_);

        nav_msgs::msg::Odometry odom;
        odom.header.stamp = current_time;
        odom.header.frame_id = "odom";
        odom.child_frame_id = "base_link";
        odom.pose.pose.position.x = this->x_;
        odom.pose.pose.position.y = this->y_;
        odom.pose.pose.position.z = 0.0;
        odom.pose.pose.orientation = tf2::toMsg(q);
        odom.twist.twist.linear.x = this->v_;
        odom.twist.twist.angular.z = this->w_;
        odom_pub_->publish(odom);

        geometry_msgs::msg::TransformStamped t;
        t.header.stamp = current_time;
        t.header.frame_id = "odom";
        t.child_frame_id = "base_link";
        t.transform.translation.x = this->x_;
        t.transform.translation.y = this->y_;
        t.transform.translation.z = 0.0;
        t.transform.rotation = tf2::toMsg(q);
        tf_broadcaster_->sendTransform(t);
    }
};


int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<OdometryNode>());
    rclcpp::shutdown();
    return 0;
}