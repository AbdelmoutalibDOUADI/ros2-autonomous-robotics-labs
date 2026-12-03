#include <memory>
#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "geometry_msgs/msg/pose_stamped.hpp"

class FusionEvaluatorNode : public rclcpp::Node {
private:
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr gt_sub_;
    rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr ekf_sub_;
    rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr filtered_path_pub_;

    nav_msgs::msg::Path filtered_path_;
    double true_x_ = 0.0;
    double true_y_ = 0.0;
    bool has_gt_ = false;
    int msg_count_ = 0;

public:
    FusionEvaluatorNode() : Node("fusion_evaluator_node") {
        filtered_path_.header.frame_id = "odom";

        // TODO 1 : Créer le Publisher sur "/path/filtered" (type nav_msgs::msg::Path)
        filtered_path_pub_= this->create_publisher<nav_msgs::msg::Path>("/path/filtered", 10);
        
        // TODO 2 : Créer le Subscriber sur "/ground_truth/odom" (callback gtCallback)
        gt_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/ground_truth/odom", 10,
            std::bind(&FusionEvaluatorNode::gtCallback, this, std::placeholders::_1));
        // TODO 3 : Créer le Subscriber sur "/odometry/filtered" (callback ekfCallback)
        ekf_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
            "/odometry/filtered", 10,
            std::bind(&FusionEvaluatorNode::ekfCallback, this, std::placeholders::_1));
        RCLCPP_INFO(this->get_logger(), "Noeud d'evaluation EKF demarre.");
    }

private:
    void gtCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        // TODO 4 : Mémoriser true_x_ et true_y_ depuis msg->pose.pose.position
        true_x_ = msg->pose.pose.position.x;
        true_y_ = msg->pose.pose.position.y;

        // et passer has_gt_ à true
        has_gt_ = true;
    }

    void ekfCallback(const nav_msgs::msg::Odometry::SharedPtr msg) {
        // TODO 5 : Ajouter la pose reçue dans filtered_path_.poses et publier filtered_path_
        // (Penser à limiter la taille du vecteur à 600 poses pour ne pas saturer RViz)
        geometry_msgs::msg::PoseStamped pose;         
        pose.header = msg->header;
        pose.pose = msg->pose.pose;

        filtered_path_.header.stamp = msg->header.stamp;   
        filtered_path_.poses.push_back(pose);
        if (filtered_path_.poses.size() > 600) filtered_path_.poses.erase(filtered_path_.poses.begin());
        filtered_path_pub_->publish(filtered_path_);
        //
        if (!has_gt_) return;



        //Erreur euclidienne = Erreur d'estimation
        // TODO 6 : Calculer l'erreur euclidienne entre (est_x, est_y) et (true_x_, true_y_)
        double est_x = msg->pose.pose.position.x;
        double est_y = msg->pose.pose.position.y;
        double error = std::sqrt((est_x - true_x_) * (est_x - true_x_) +
                                 (est_y - true_y_) * (est_y - true_y_));

        msg_count_++;
        // Afficher l'erreur tous les 30 messages avec RCLCPP_INFO
        if (msg_count_ >= 30) {
            RCLCPP_INFO(this->get_logger(), "Erreur euclidienne : e =  %.3f m", error);
            msg_count_ = 0;          // on repart de zéro
        }
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<FusionEvaluatorNode>());
    rclcpp::shutdown();
    return 0;
}