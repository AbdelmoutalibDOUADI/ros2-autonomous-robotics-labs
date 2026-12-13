#include <cmath>
#include <memory>
#include <string>

#include "geometry_msgs/msg/pose_stamped.hpp"
#include "nav_msgs/msg/occupancy_grid.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "nav_msgs/msg/path.hpp"
#include "rclcpp/rclcpp.hpp"
#include "tf2/exceptions.h"
#include "tf2_ros/buffer.h"
#include "tf2_ros/transform_listener.h"

class SlamMonitorNode : public rclcpp::Node {
public:
  SlamMonitorNode() : Node("slam_monitor_node") {
    // Initialisation du buffer et du listener TF2
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    // Souscriptions aux capteurs et à la carte SLAM
    odom_sub_ = this->create_subscription<nav_msgs::msg::Odometry>(
        "/odom", 10,
        std::bind(&SlamMonitorNode::odom_callback, this, std::placeholders::_1));

    map_sub_ = this->create_subscription<nav_msgs::msg::OccupancyGrid>(
        "/map", 10,
        std::bind(&SlamMonitorNode::map_callback, this, std::placeholders::_1));

    // Publications des trajectoires pour visualisation comparative dans RViz2
    slam_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/path/slam", 10);
    odom_path_pub_ = this->create_publisher<nav_msgs::msg::Path>("/path/odom_raw", 10);

    slam_path_.header.frame_id = "map";
    odom_path_.header.frame_id = "map";

    // Timer de suivi TF à 10 Hz
    timer_ = this->create_wall_timer(
        std::chrono::milliseconds(100),
        std::bind(&SlamMonitorNode::timer_callback, this));

    RCLCPP_INFO(this->get_logger(), "Nœud SLAM Monitor démarré.");
  }

private:
  void odom_callback(const nav_msgs::msg::Odometry::SharedPtr msg) {
    last_odom_x_ = msg->pose.pose.position.x;
    last_odom_y_ = msg->pose.pose.position.y;
    has_odom_ = true;

    // TODO 1 : Ajouter la pose odométrique brute dans odom_path_ et publier
    // sur odom_path_pub_ (utilisez msg->header.stamp et frame_id = "map").
    // Enlever le premier élément de odom_path_ si la taille dépasse 2000.
    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = msg->header.stamp;
    pose.header.frame_id = "map";          // tracée dans le repère map pour la comparer au SLAM
    pose.pose = msg->pose.pose;            // position + orientation données par l'odométrie

    odom_path_.header.stamp = msg->header.stamp;
    odom_path_.poses.push_back(pose);
    if (odom_path_.poses.size() > 2000) {
      odom_path_.poses.erase(odom_path_.poses.begin());   // retire la pose la plus ancienne
    }
    odom_path_pub_->publish(odom_path_);
  }

  void timer_callback() {
    if (!has_odom_) {
      return;
    }

    geometry_msgs::msg::TransformStamped tf_map_base;
    try {
      // TODO 2 : Interroger tf_buffer_ pour récupérer la transformation
      // entre "map" (repère cible) et "base_link" (repère source) à tf2::TimePointZero.
      tf_map_base = tf_buffer_->lookupTransform("map", "base_link", tf2::TimePointZero);
    } catch (const tf2::TransformException &ex) {
      RCLCPP_WARN_THROTTLE(
          this->get_logger(), *this->get_clock(), 3000,
          "En attente de la TF map -> base_link : %s", ex.what());
      return;
    }

    // TODO 3 : Extraire la position SLAM (x_slam, y_slam) depuis tf_map_base,
    // calculer la dérive odométrique compensée :
    // drift = sqrt((x_slam - last_odom_x_)^2 + (y_slam - last_odom_y_)^2),
    // ajouter la pose à slam_path_ et publier sur slam_path_pub_.
    double x_slam = tf_map_base.transform.translation.x;
    double y_slam = tf_map_base.transform.translation.y;

    // Dérive odométrique compensée : écart entre la position SLAM et la position odométrique
    double drift = std::sqrt((x_slam - last_odom_x_) * (x_slam - last_odom_x_) +
                             (y_slam - last_odom_y_) * (y_slam - last_odom_y_));

    geometry_msgs::msg::PoseStamped pose;
    pose.header.stamp = tf_map_base.header.stamp;
    pose.header.frame_id = "map";
    pose.pose.position.x = x_slam;
    pose.pose.position.y = y_slam;
    pose.pose.position.z = tf_map_base.transform.translation.z;
    pose.pose.orientation = tf_map_base.transform.rotation;

    slam_path_.header.stamp = pose.header.stamp;
    slam_path_.poses.push_back(pose);
    if (slam_path_.poses.size() > 2000) {
      slam_path_.poses.erase(slam_path_.poses.begin());
    }
    slam_path_pub_->publish(slam_path_);

    RCLCPP_INFO_THROTTLE(this->get_logger(), *this->get_clock(), 2000,
                         "Derive odometrique compensee : %.3f m", drift);
  }

  void map_callback(const nav_msgs::msg::OccupancyGrid::SharedPtr msg) {
    // TODO 4 : Parcourir le vecteur msg->data (valeurs : -1 inconnu, 0 libre, 100 occupé).
    // Compter les cellules libres et occupées, puis calculer la surface explorée
    // en m² sachant que l'aire d'une cellule vaut (resolution * resolution).
    // Afficher un bilan périodique avec RCLCPP_INFO.
    size_t libres = 0, occupees = 0, inconnues = 0;
    for (int8_t valeur : msg->data) {
      if (valeur == -1)      inconnues++;   // jamais vue par le LiDAR
      else if (valeur == 0)  libres++;      // espace libre
      else                   occupees++;    // obstacle (100)
    }

    double aire_cellule = msg->info.resolution * msg->info.resolution;   // m² par cellule
    double surface_libre = libres * aire_cellule;
    double surface_occupee = occupees * aire_cellule;
    double surface_totale = surface_libre + surface_occupee;            // = surface explorée

    RCLCPP_INFO(this->get_logger(),
                "Carte %ux%u | explore : %.2f m2 (libre %.2f m2, murs %.2f m2) | inconnu : %zu cellules",
                msg->info.width, msg->info.height,
                surface_totale, surface_libre, surface_occupee, inconnues);
  }

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<nav_msgs::msg::Odometry>::SharedPtr odom_sub_;
  rclcpp::Subscription<nav_msgs::msg::OccupancyGrid>::SharedPtr map_sub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr slam_path_pub_;
  rclcpp::Publisher<nav_msgs::msg::Path>::SharedPtr odom_path_pub_;
  rclcpp::TimerBase::SharedPtr timer_;

  nav_msgs::msg::Path slam_path_;
  nav_msgs::msg::Path odom_path_;

  double last_odom_x_{0.0};
  double last_odom_y_{0.0};
  bool has_odom_{false};
};

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<SlamMonitorNode>());
  rclcpp::shutdown();
  return 0;
}