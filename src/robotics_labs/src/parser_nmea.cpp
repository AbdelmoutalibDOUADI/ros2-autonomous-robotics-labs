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
};

class NmeaParser {
public:
    static bool verifyChecksum(const std::string& nmea_sentence) {
        // TODO : Isoler le checksum fourni en fin de trame (après le '*')
        // TODO : Recalculer le checksum avec un XOR sur les caractères entre '$' et '*'
        // TODO : Comparer et retourner vrai si valide, faux sinon
        return false;
    }

    static GpsData parseGGA(const std::string& sentence) {
        GpsData data;
        // TODO : Vérifier le checksum
        // TODO : Découper la trame selon les virgules (',')
        // TODO : Si la trame est de type GGA, extraire la latitude, longitude et altitude
        // TODO : Convertir le format Degrés/Minutes (DDMM.MMMM) en Degrés Décimaux
        // TODO : Prendre en compte les indicateurs N/S et E/W
        return data;
    }
};




