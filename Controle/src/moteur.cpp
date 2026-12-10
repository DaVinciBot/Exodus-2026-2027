// Fichier pour implémenter les fonctions de la classe MoteurBrushless déclarée dans moteur.h, pour pouvoir controller et avoir un retour d'information sur les moteurs brushless.
// Pour empécher l'encodeur de donner des fausses valeurs dangereuses, on peut créer une fonction qui vérifie qu'à chaque boucle, l'angle du moteur de varie que d'une quatité maximale définie par rapport à la dernière boucle (si l'encodeur bouge mais n'est pas débranché, il va d'un coup donner une valeur d'angle possible mais incohérente par rapport à la valeur précédente)
#include "moteur.h"
#include "securite.h"

MoteurBrushless::MoteurBrushless(int can_id, const ConfigMoteur& config)
    : _can_id(can_id), _config(config) {
    // Le constructeur ne fait aucune opération matérielle avant setup()
}

void MoteurBrushless::Init() {
    _vesc.setSerialPort(&Serial2);
    _vesc.setDebugPort(&Serial);
    _dernierTempsMs = millis();
    Logger::Log("Communication série pour le VESC " + String(_can_id) + " prête sur RXD2: " + String(RXD2) + " et TXD2: " + String(TXD2));
}

void MoteurBrushless::Stop() {
    _vesc.setCurrent(0.0f, _can_id); //on met le courant à 0 pr arreter
    if (Logger::EstActif()) {
        Logger::Log("Arrêt libre du moteur (ID " + String(_can_id) + "). Angle: " + String(Position(), 1) + "°");
    }
}

float MoteurBrushless::Position() const { // Retourne l'angle anatomique relatif de l'articulation en degrés (0° = bras vertical vers le bas)
                                          // parce que l'angle mesuré n'est pas que l'angle du bras, mais aussi celui du corps
    float brut = _vesc.data.pidPos - _config.offsetZeroDeg;//on regarde la position du vesc et on lui enelve l'offset

    while (brut > 180.0f) brut -= 360.0f;
    while (brut < -180.0f) brut += 360.0f;

    return brut * _config.sensMoteur;
}


float MoteurBrushless::CalculerCourantButee(float posActuelle) const {
    if (posActuelle < _config.angleMinDeg) {
        float depassement = _config.angleMinDeg - posActuelle;
        return _config.kpButee * depassement;  // Courant positif : ramène le bras vers le haut
    }
    if (posActuelle > _config.angleMaxDeg) {
        float depassement = posActuelle - _config.angleMaxDeg;
        return -_config.kpButee * depassement; // Courant négatif : ramène le bras vers le bas
    }
    return 0.0f;
}

void MoteurBrushless::SetCurrent(float courantAnatomique) {
    float posActuelle = Position();

    // 1. Butée dure de sécurité : verrouillage immédiat si dépassement > 5° hors plage anatomique
    if (posActuelle < (_config.angleMinDeg - 5.0f) || posActuelle > (_config.angleMaxDeg + 5.0f)) {
        Logger::Log("ERREUR CRITIQUE : Dépassement butée moteur ID " + String(_can_id) + " (" + String(posActuelle, 1) + "°)");
        ArretSecurite();
        Securite::Declencher(DEFAUT_BUTEE, _can_id);
        return;
    }

    // 2. En zone de butée douce, bloque toute consigne qui pousserait vers l'extérieur
    if ((posActuelle <= _config.angleMinDeg && courantAnatomique < 0.0f) ||
        (posActuelle >= _config.angleMaxDeg && courantAnatomique > 0.0f)) {
        courantAnatomique = 0.0f;
    }

    float courantButee = CalculerCourantButee(posActuelle);
    float courantTotal = constrain(courantAnatomique + courantButee, -_config.courantMax, _config.courantMax);

    float courantMoteur = courantTotal * _config.sensMoteur;
    _vesc.setCurrent(courantMoteur, _can_id);
}

void MoteurBrushless::CompenserGravite(float masseChargeKg) { // Mode qui compense seulement les poids
    float angleRad = Position() * DEG_TO_RAD;
    float courantGravite = (_config.kGraviteBras + _config.kGraviteCharge * masseChargeKg) * sinf(angleRad);
    SetCurrent(courantGravite);
}

void MoteurBrushless::MaintenirPosition(float angleCibleDeg, float masseChargeKg) { // Remplace SetPosition()
    angleCibleDeg = constrain(angleCibleDeg, _config.angleMinDeg, _config.angleMaxDeg);

    unsigned long maintenantMs = millis();
    float dt = (maintenantMs - _dernierTempsMs) / 1000.0f;
    _dernierTempsMs = maintenantMs;
    if (dt <= 0.0001f || dt > 0.1f) dt = 0.01f;  

    float angleActuel = Position();
    float vitesseAngulaire = (angleActuel - _anglePrecedent) / dt;
    _anglePrecedent = angleActuel;

    float angleRad = angleActuel * DEG_TO_RAD;
    float courantGravite = (_config.kGraviteBras + _config.kGraviteCharge * masseChargeKg) * sinf(angleRad);

    float erreur = angleCibleDeg - angleActuel;
    float courantPD = (_config.kp * erreur) - (_config.kd * vitesseAngulaire);

    SetCurrent(courantGravite + courantPD);
}


void MoteurBrushless::PrintData() { // Affiche les données actuelles du moteur (position, RPM, température, etc.)
    Logger::Log("Position actuelle du moteur: " + String(_vesc.data.pidPos));
    Logger::Log("RPM actuel du moteur: " + String(_vesc.data.rpm));
    Logger::Log("Température du moteur: " + String(_vesc.data.tempMotor));
    _vesc.printVescValues();
}


float MoteurBrushless::EstimerChargeKg(float brasDeLevierMetres, float kt) const {
    // Couple moteur Tau = Kt * I (en N.m)
    // Force F = Tau / L (en N)
    // Masse = F / g (en kg), avec g ≈ 9.81 m/s²
    if (brasDeLevierMetres <= 0.001f) return 0.0f;

    float sinAngle = fabsf(sinf(Position() * DEG_TO_RAD));
    if (sinAngle < 0.15f) return 0.0f; // Bras quasi vertical (< 8.6°) : calcul non significatif

    float courant = fabsf(_vesc.data.avgMotorCurrent);
    float couple = courant * kt; // N.m
    float chargeKg = couple / (brasDeLevierMetres * 9.81f * sinAngle); //Pour l'instant mis en cte, a changer si nécéssaire
    return chargeKg;
}

bool MoteurBrushless::Actualiser() {
    bool commOk = _vesc.getVescValues(_can_id);

    // Tolère jusqu'à ECHECS_COMM_MAX (3) pertes de trame consécutives avant de verrouiller
    if (!commOk) {
        if (Securite::SignalerComm(_can_id, false)) {
            ArretSecurite();
            Securite::Declencher(DEFAUT_COMM_VESC, _can_id);
        }
        return false;
    }
    Securite::SignalerComm(_can_id, true);

    if (_vesc.data.error != 0) {
        Logger::Log("ERREUR CRITIQUE : Défaut matériel VESC/Encodeur (ID: " + String(_can_id) + "), code = " + String(_vesc.data.error));
        ArretSecurite();
        Securite::Declencher(DEFAUT_VESC, _can_id);
        return false;
    }

    if (!VerifierCoherenceEncodeur()) {
        ArretSecurite();
        Securite::Declencher(DEFAUT_ENCODEUR, _can_id);
        return false;
    }

    return true;
}

bool MoteurBrushless::VerifierCoherenceEncodeur() {
    float posActuelle = _vesc.data.pidPos;

    if (!_positionInitialisee) {
        _dernierePosition = posActuelle;
        _positionInitialisee = true;
        return true;
    }

    // Distance angulaire circulaire minimale (gère le passage 359° -> 0°)
    float variation = Securite::DistanceAngulaire(posActuelle, _dernierePosition);

    if (variation > DELTA_MAX_ANGLE) {
        Logger::Log("ERREUR : Saut d'angle encodeur sur VESC " + String(_can_id) +
                    " (" + String(_dernierePosition) + "° -> " + String(posActuelle) + "°)");
        return false;
    }

    _dernierePosition = posActuelle;
    return true;
}

void MoteurBrushless::ArretSecurite() {
    // Mode SET_CURRENT à 0 A, le moteur est libre donc le bras n'est plus retenu.
    _vesc.setCurrent(0.0f, _can_id);
}

EtatThermique MoteurBrushless::VerifierTemperature() {
    float temp = GetTempMotor(); // passe par GetTempMotor() pour prendre en compte la température simulée en mode test
    EtatThermique precedent = _etatThermique;

    if (temp >= TEMP_CRITIQUE_MOTEUR) {
        _etatThermique = THERMIQUE_CRITIQUE;
    }
    else if (_etatThermique == THERMIQUE_CRITIQUE && temp > TEMP_REARMEMENT_MOTEUR) {
        // on reste en arrêt critique tant que le moteur n'a pas suffisamment refroidi
    }
    else if (temp >= TEMP_ALERTE_MOTEUR) {
        _etatThermique = THERMIQUE_ALERTE;
    }
    else {
        _etatThermique = THERMIQUE_NORMAL;
    }

    if (_etatThermique != precedent) { // On ne log que les changements d'état pour pas que y'est 40 000 logs par seconde.
        static const char* noms[] = {"NORMAL", "ALERTE", "CRITIQUE"};
        Logger::Log("Etat thermique VESC " + String(_can_id) + " : " + noms[precedent] + " -> " + noms[_etatThermique] +
                    " (" + String(temp, 1) + " °C)");
    }
    return _etatThermique;
}