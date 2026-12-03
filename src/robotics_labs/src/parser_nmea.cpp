#include <iostream>
#include <string>
#include <sstream>
#include <vector>
#include <iomanip>

// --- Exercice Bonus : Parser NMEA ---
struct GpsData {
    double latitude{0.0};
    double longitude{0.0};
    double altitude{0.0};
    int fix_quality{0};
    bool valid{false};
    // Ajouts demandés par le sujet
    std::string time;            // heure UTC (hhmmss.ss)
    double speed_knots{0.0};     // vitesse au sol (noeuds) - trame RMC
    double speed_ms{0.0};        // vitesse au sol (m/s)
    double course_deg{0.0};      // cap de déplacement (degrés) - trame RMC
};

class NmeaParser {
public:
    static bool verifyChecksum(const std::string& nmea_sentence) {
        // La trame doit commencer par '$' et contenir un '*'
        if (nmea_sentence.empty() || nmea_sentence[0] != '$') {
            return false;
        }
        size_t star = nmea_sentence.find('*');
        if (star == std::string::npos || star + 3 > nmea_sentence.size()) {
            return false;
        }

        // TODO : Isoler le checksum fourni en fin de trame (après le '*')
        std::string given_hex = nmea_sentence.substr(star + 1, 2);
        int given = 0;
        try {
            given = std::stoi(given_hex, nullptr, 16);   // "47" (hexa) -> 71
        } catch (...) {
            return false;
        }

        // TODO : Recalculer le checksum avec un XOR sur les caractères entre '$' et '*'
        unsigned char computed = 0;
        for (size_t i = 1; i < star; ++i) {
            computed ^= static_cast<unsigned char>(nmea_sentence[i]);
        }

        // TODO : Comparer et retourner vrai si valide, faux sinon
        return computed == given;
    }

    static GpsData parseGGA(const std::string& sentence) {
        GpsData data;
        // TODO : Vérifier le checksum
        if (!verifyChecksum(sentence)) {
            return data;   // valid = false
        }

        // TODO : Découper la trame selon les virgules (',')
        std::vector<std::string> f = split(sentence);

        // TODO : Si la trame est de type GGA, extraire la latitude, longitude et altitude
        // $xxGGA,heure,lat,N/S,lon,E/W,fix,nb_sat,HDOP,alt,M,...
        //   [0]   [1]  [2] [3] [4] [5] [6]  [7]   [8] [9]
        if (f.size() < 10 || f[0].size() < 5 || f[0].substr(2, 3) != "GGA") {
            return data;
        }

        data.time = f[1];
        data.fix_quality = f[6].empty() ? 0 : std::stoi(f[6]);
        if (data.fix_quality == 0 || f[2].empty() || f[4].empty()) {
            return data;   // pas de fix -> position non valide
        }

        // TODO : Convertir le format Degrés/Minutes (DDMM.MMMM) en Degrés Décimaux
        // TODO : Prendre en compte les indicateurs N/S et E/W
        data.latitude  = dmToDecimal(f[2], f[3]);
        data.longitude = dmToDecimal(f[4], f[5]);
        data.altitude  = f[9].empty() ? 0.0 : std::stod(f[9]);
        data.valid = true;
        return data;
    }

    static GpsData parseRMC(const std::string& sentence) {
        GpsData data;
        if (!verifyChecksum(sentence)) {
            return data;
        }

        // $xxRMC,heure,statut,lat,N/S,lon,E/W,vitesse(noeuds),cap,date,...
        //   [0]   [1]   [2]   [3] [4] [5] [6]      [7]        [8]  [9]
        std::vector<std::string> f = split(sentence);
        if (f.size() < 9 || f[0].size() < 5 || f[0].substr(2, 3) != "RMC") {
            return data;
        }

        data.time = f[1];
        if (f[2] != "A") {          // A = Active (valide), V = Void (invalide)
            return data;
        }

        data.latitude    = dmToDecimal(f[3], f[4]);
        data.longitude   = dmToDecimal(f[5], f[6]);
        data.speed_knots = f[7].empty() ? 0.0 : std::stod(f[7]);
        data.speed_ms    = data.speed_knots * 0.514444;   // 1 noeud = 0.514444 m/s
        data.course_deg  = f[8].empty() ? 0.0 : std::stod(f[8]);
        data.valid = true;
        return data;
    }

private:
    // Découpe la partie entre '$' et '*' selon les virgules (garde les champs vides)
    static std::vector<std::string> split(const std::string& sentence) {
        std::vector<std::string> fields;
        size_t star = sentence.find('*');
        std::string body = sentence.substr(1, star - 1);
        std::stringstream ss(body);
        std::string field;
        while (std::getline(ss, field, ',')) {
            fields.push_back(field);
        }
        if (!body.empty() && body.back() == ',') {
            fields.push_back("");   // dernier champ vide
        }
        return fields;
    }

    // DDMM.MMMM (ou DDDMM.MMMM) -> degrés décimaux, signe selon N/S/E/W
    static double dmToDecimal(const std::string& value, const std::string& hemi) {
        if (value.empty()) {
            return 0.0;
        }
        double raw = std::stod(value);              // ex : 4807.038
        int degrees = static_cast<int>(raw / 100);  // 48
        double minutes = raw - degrees * 100;       // 7.038
        double decimal = degrees + minutes / 60.0;  // 48.1173
        if (hemi == "S" || hemi == "W") {
            decimal = -decimal;
        }
        return decimal;
    }
};

// Petit programme de test (compilable sans ROS : g++ parser_nmea.cpp -o parser_nmea)
int main() {
    std::cout << std::fixed << std::setprecision(6);

    const std::string gga = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*47";
    const std::string rmc = "$GPRMC,123519,A,4807.038,N,01131.000,E,022.4,084.4,230394,003.1,W*6A";
    const std::string bad = "$GPGGA,123519,4807.038,N,01131.000,E,1,08,0.9,545.4,M,46.9,M,,*48";

    GpsData g = NmeaParser::parseGGA(gga);
    std::cout << "GGA valide=" << g.valid << " heure=" << g.time
              << " lat=" << g.latitude << " lon=" << g.longitude
              << " alt=" << g.altitude << " m fix=" << g.fix_quality << "\n";

    GpsData r = NmeaParser::parseRMC(rmc);
    std::cout << "RMC valide=" << r.valid << " heure=" << r.time
              << " vitesse=" << r.speed_knots << " noeuds (" << r.speed_ms << " m/s)"
              << " cap=" << r.course_deg << " deg\n";

    GpsData b = NmeaParser::parseGGA(bad);
    std::cout << "Trame corrompue -> valide=" << b.valid << "\n";
    return 0;
}
