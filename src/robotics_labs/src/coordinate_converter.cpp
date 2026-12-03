#include <cmath>

// --- Exercice 1 : Changements de référentiels ---
struct Point3D {
    double x;
    double y;
    double z;
};

class CoordinateConverter {
private:
    static constexpr double a = 6378137.0;            // Demi-grand axe WGS84 (m)
    static constexpr double f = 1.0 / 298.257223563;  // Aplatissement
    static constexpr double e2 = (2.0 * f) - (f * f); // TODO : Calculer l'excentricité au carré (e2) si nécessaire

public:
    // Convertir les coordonnées WGS84 (Lat, Lon en radians) vers ECEF
    static Point3D geodeticToEcef(double lat, double lon, double alt) {
        Point3D ecef{0.0, 0.0, 0.0};
        // TODO : Implémenter la formule de conversion Géodésique vers ECEF
        double N = a / std::sqrt(1 - e2 * std::sin(lat) * std::sin(lat));
        ecef.x = (N + alt) * std::cos(lat) * std::cos(lon);
        ecef.y = (N + alt) * std::cos(lat) * std::sin(lon);
        ecef.z = (N * (1 - e2) + alt) * std::sin(lat);
        return ecef;
    }

    // Convertir les coordonnées ECEF vers le plan tangent local ENU
    static Point3D ecefToEnu(const Point3D& target_ecef, const Point3D& ref_ecef, double ref_lat, double ref_lon) {
        Point3D enu{0.0, 0.0, 0.0};
        // TODO : Calculer les deltas (dx, dy, dz) entre target et reference
        double dx = target_ecef.x - ref_ecef.x;
        double dy = target_ecef.y - ref_ecef.y;
        double dz = target_ecef.z - ref_ecef.z;
        // TODO : Appliquer la matrice de rotation pour passer en repère East-North-Up
        enu.x = -std::sin(ref_lon) * dx + std::cos(ref_lon) * dy;                     // Est
        enu.y = -std::sin(ref_lat) * std::cos(ref_lon) * dx
                - std::sin(ref_lat) * std::sin(ref_lon) * dy
                + std::cos(ref_lat) * dz;                                             // Nord
        enu.z =  std::cos(ref_lat) * std::cos(ref_lon) * dx
                + std::cos(ref_lat) * std::sin(ref_lon) * dy
                + std::sin(ref_lat) * dz;                                             // Haut
        return enu;
    }
};