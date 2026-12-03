#include <memory>
#include <cmath>
#include "rclcpp/rclcpp.hpp"
#include "sensor_msgs/msg/nav_sat_fix.hpp"
#include "nav_msgs/msg/odometry.hpp"
#include "coordinate_converter.cpp"

// --- Exercice 2 : Noeud de géoréférencement ---
class GpsGeorefNode : public rclcpp::Node {
private:
    rclcpp::Subscription<sensor_msgs::msg::NavSatFix>::SharedPtr gps_sub_;
    rclcpp::Publisher<nav_msgs::msg::Odometry>::SharedPtr local_pose_pub_;

    bool is_origin_set_{false};
    
    // Coordonnées de référence géodésiques (en radians et mètres)
    double lat_ref_rad_{0.0};
    double lon_ref_rad_{0.0};
    double alt_ref_{0.0};

    // Position ECEF de l'origine
    Point3D ref_ecef_{0.0, 0.0, 0.0};

    double degToRad(double degrees) {
        return degrees * M_PI / 180.0;
    }

public:
    GpsGeorefNode() : Node("gps_georef_node") {
        local_pose_pub_ = this->create_publisher<nav_msgs::msg::Odometry>("/gps/local_pose", 10);
        
        gps_sub_ = this->create_subscription<sensor_msgs::msg::NavSatFix>(
            "/gps/fix", 10,
            std::bind(&GpsGeorefNode::gpsCallback, this, std::placeholders::_1)
        );
    }

private:
    void gpsCallback(const sensor_msgs::msg::NavSatFix::SharedPtr msg) {
        if (msg->status.status == sensor_msgs::msg::NavSatStatus::STATUS_NO_FIX) {
            RCLCPP_WARN(this->get_logger(), "En attente du signal GPS...");
            return;
        }

        double lat_rad = degToRad(msg->latitude);
        double lon_rad = degToRad(msg->longitude);
        double alt = msg->altitude;

        // TODO 1 : Initialisation du repère d'origine au premier point reçu
        if (!is_origin_set_) {
            // 1. Sauvegarder lat_ref_rad_, lon_ref_rad_ et alt_ref_
            lat_ref_rad_=lat_rad;
            lon_ref_rad_=lon_rad;
            alt_ref_=alt;
            // 2. Calculer ref_ecef_ en utilisant CoordinateConverter::geodeticToEcef(...)
            ref_ecef_ = CoordinateConverter::geodeticToEcef(lat_ref_rad_, lon_ref_rad_, alt_ref_);
            // 3. Passer is_origin_set_ à true
             is_origin_set_ = true;
            
            RCLCPP_INFO(this->get_logger(), "Origine GPS locale enregistree !");
            return;
        }

        // TODO 2 : Calculer la position ECEF du point courant
        Point3D current_ecef = CoordinateConverter::geodeticToEcef(lat_rad, lon_rad, alt);

        // TODO 3 : Convertir la position ECEF en ENU locale
        Point3D enu = CoordinateConverter::ecefToEnu(current_ecef, ref_ecef_, lat_ref_rad_, lon_ref_rad_);

        // TODO 4 : Remplir et publier le message d'odométrie sur /gps/local_pose
        auto local_msg = nav_msgs::msg::Odometry();
        local_msg.header.stamp = msg->header.stamp;
        local_msg.header.frame_id = "odom";
        local_msg.child_frame_id = "gps_link";
	// ...
        // Affecter enu.x, enu.y, enu.z dans local_msg.pose.pose.position
        local_msg.pose.pose.position.x = enu.x;   // Est
        local_msg.pose.pose.position.y = enu.y;   // Nord
        local_msg.pose.pose.position.z = enu.z;   // Haut
        local_msg.pose.pose.orientation.w = 1.0;  // pas de rotation
        local_pose_pub_->publish(local_msg);
    }
};

int main(int argc, char** argv) {
    rclcpp::init(argc, argv);
    rclcpp::spin(std::make_shared<GpsGeorefNode>());
    rclcpp::shutdown();
    return 0;
}





