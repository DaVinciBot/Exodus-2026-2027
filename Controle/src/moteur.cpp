// Fichier pour implémenter les fonctions de la classe MoteurBrushless déclarée dans moteur.h, pour pouvoir controller et avoir un retour d'information sur les moteurs brushless.
// Pour empécher l'encodeur de donner des fausses valeurs dangereuses, on peut créer une fonction qui vérifie qu'à chaque boucle, l'angle du moteur de varie que d'une quatité maximale définie par rapport à la dernière boucle (si l'encodeur bouge mais n'est pas débranché, il va d'un coup donner une valeur d'angle possible mais incohérente par rapport à la valeur précédente)
// ================= FONCTIONNEMENT DE LA CLASSE MOTEURBRUSHLESS ==================
// Rôle : piloter une articulation. Un objet = un moteur + son VESC + son encodeur (4 objets créés dans config.cpp).
// --- Déroulement ---
// 1. Init() : prépare la liaison avec le VESC, une seule fois au démarrage
// 2. Actualiser() : à chaque tour, lit le VESC et vérifie que les mesures sont fiables
// 3. les fonctions Get...() : renvoient ces dernières mesures, sans interroger de nouveau le VESC
// 4. CompenserGravite() ou MaintenirPosition() : calculent un courant, puis l'envoient avec SetCurrent()
// --- Méthodes à ne pas confondre ---
// SetCurrent()           : envoie un courant après contrôle des butées, c'est la seule à utiliser pour bouger
// CalculerCourantButee() : calcule le courant de rappel, sans rien envoyer
// CompenserGravite()     : porte le poids, le bras reste libre de bouger
// MaintenirPosition()    : porte le poids et ramène le bras à un angle précis
// Stop() / ArretSecurite() : les deux mettent le moteur à 0 A, la première affiche en plus un message
// VerifierTemperature()  : calcule l'état thermique, GetEtatThermique() : redonne le dernier calculé
// --- Deux angles différents ---
// _vesc.data.pidPos : angle brut de l'encodeur
// Position()        : angle réel du bras (0° = bras vers le bas), corrigé de l'offset et du sens du moteur
// --- Variables à ne pas confondre ---
// _dernierePosition : dernier angle brut valide, pour détecter un saut de l'encodeur
// _anglePrecedent   : dernier angle du bras, pour calculer la vitesse dans MaintenirPosition()
// _config           : réglages de l'articulation (butées, gains, courant max), donnés par config.cpp
// ================================================================================
#include "moteur.h"
#include "securite.h"

MoteurBrushless::MoteurBrushless(int can_id, const ConfigMoteur& config)
    : _can_id(can_id), _config(config) { //c'est le constructeur de la classe, can_id est le CAN pour le bus et config c'est la configuration du moteur
    // Le constructeur ne fait aucune opération matérielle avant setup()
}

void MoteurBrushless::Init() {
    _vesc.setSerialPort(&Serial2); //la communication avec le vesc se fait avec le serial2
    _vesc.setDebugPort(&Serial); //les messages de debugage passent par le serial
    _dernierTempsMs = millis(); //millis retourne les ms écoulés depuis le démarrage de la carte
    Logger::Log("Communication série pour le VESC " + String(_can_id) + " prête sur RXD2: " + String(RXD2) + " et TXD2: " + String(TXD2)); //affiche les infos du vesc, broche émission et réception
}

void MoteurBrushless::Stop() {
    _vesc.setCurrent(0.0f, _can_id); //on met le courant à 0A pr arreter le vesc d'id : _can_id
    if (Logger::EstActif()) {//si le logger est activé
        Logger::Log("Arrêt libre du moteur (ID " + String(_can_id) + "). Angle: " + String(Position(), 1) + "°");//on affiche le moteur arreté et son angle
    }
}

float MoteurBrushless::Position() const { // Retourne l'angle anatomique relatif de l'articulation en degrés (0° = bras vertical vers le bas)
                                          // parce que l'angle mesuré n'est pas que l'angle du bras, mais aussi celui du corps
    float brut = _vesc.data.pidPos - _config.offsetZeroDeg;//on regarde la position du vesc et on lui enelve l'offset (qui sert à corriger la valeur de base de l'angle)

    while (brut > 180.0f) brut -= 360.0f; //on fait les modulo 360 pr rester dans un encadrement logique
    while (brut < -180.0f) brut += 360.0f;

    return brut * _config.sensMoteur;// retourne l'angle et le sens du moteur pour avoir une valeur claire
}


// Butée virtuelle : agit comme un ressort qui ramène le bras dans la plage autorisée.
// Courant de rappel (A) = kpButee x dépassement (°), 0 si le bras est dans la plage.
float MoteurBrushless::CalculerCourantButee(float posActuelle) const {
    if (posActuelle < _config.angleMinDeg) {//si le bras est trop tendu
        float depassement = _config.angleMinDeg - posActuelle; //le depassement est la difference du minimum et de notre position
        return _config.kpButee * depassement;  // Courant positif : ramène le bras vers le haut (proportionnellement au dépassement de l'angle)
    }
    if (posActuelle > _config.angleMaxDeg) {
        float depassement = posActuelle - _config.angleMaxDeg;
        return -_config.kpButee * depassement; // Courant négatif (y a un moins devant l'expression) : ramène le bras vers le bas
    }
    return 0.0f; //si pas de pb, on fait rien
}

// Envoie un courant (A) au moteur en respectant les butées. Positif = le bras se plie ou se lève.
// Toute commande doit passer par ici : c'est le seul endroit où les butées sont vérifiées.
void MoteurBrushless::SetCurrent(float courantAnatomique) {
    float posActuelle = Position(); //on prend la position

    // 1. Butée dure de sécurité : verrouillage immédiat si dépassement > 5° hors plage anatomique
    if (posActuelle < (_config.angleMinDeg - 5.0f) || posActuelle > (_config.angleMaxDeg + 5.0f)) {
        Logger::Log("ERREUR CRITIQUE : Dépassement butée moteur ID " + String(_can_id) + " (" + String(posActuelle, 1) + "°)");
        ArretSecurite(); //on arrete net l'exosquellette
        Securite::Declencher(DEFAUT_BUTEE, _can_id); //détection d'erreur de type defaut butée sur le moteur identifié
        return;
    }

    // 2. En zone de butée douce, bloque toute consigne qui pousserait vers l'extérieur
    if ((posActuelle <= _config.angleMinDeg && courantAnatomique < 0.0f) || //si le moteur est déjà dans une zone à risque et qu'il a du courant
        (posActuelle >= _config.angleMaxDeg && courantAnatomique > 0.0f)) {
        courantAnatomique = 0.0f;//on regle le courant lié juste au bras à 0
    }

    float courantButee = CalculerCourantButee(posActuelle);//on corrige le courant
    float courantTotal = constrain(courantAnatomique + courantButee, -_config.courantMax, _config.courantMax);//somme les deux courants

    float courantMoteur = courantTotal * _config.sensMoteur; //on oriente le moteur 
    _vesc.setCurrent(courantMoteur, _can_id);//on envoie le courant dans un moteur 
}

// Compense le poids du bras et de la charge. Couple du poids = m x g x L x sin(angle) :
// nul quand le bras pend (0°), maximal à l'horizontale (90°).
void MoteurBrushless::CompenserGravite(float masseChargeKg) { 
    float angleRad = Position() * DEG_TO_RAD; //on calcule l'angle radian pr utilisation du sinus
    float courantGravite = (_config.kGraviteBras + _config.kGraviteCharge * masseChargeKg) * sinf(angleRad); //on calcule le courant requis pour maintenir la position
    SetCurrent(courantGravite);//on envoie ce courant
}

// Maintient un angle : courant = kp x erreur - kd x vitesse + compensation de gravité.
// kp ramène vers la cible (ressort), kd freine le mouvement pour éviter les oscillations (amortisseur).
void MoteurBrushless::MaintenirPosition(float angleCibleDeg, float masseChargeKg) { 
    angleCibleDeg = constrain(angleCibleDeg, _config.angleMinDeg, _config.angleMaxDeg);//verification qu el'angle est dans le bon intervalle

    unsigned long maintenantMs = millis();//recupere le temps depuis le démarrage de la carte
    float dt = (maintenantMs - _dernierTempsMs) / 1000.0f; //calcul temps depuis dernière execution
    _dernierTempsMs = maintenantMs; //mémorisé pour le prochain appel
    if (dt <= 0.0001f || dt > 0.1f) dt = 0.01f;  //on vérifie que le temps est cohérent pour éviter des valeurs de vitesse aberrante

    float angleActuel = Position(); // on prend l'angle actuel
    float vitesseAngulaire = (angleActuel - _anglePrecedent) / dt; //on calcul la vitesse avec delta angle/ delta temps
    _anglePrecedent = angleActuel; //on prend un nouvel angle

    float angleRad = angleActuel * DEG_TO_RAD; //on refait l'angle radian
    float courantGravite = (_config.kGraviteBras + _config.kGraviteCharge * masseChargeKg) * sinf(angleRad);//on calcule le courant de compensation de la gravité

    float erreur = angleCibleDeg - angleActuel;//calcul de l'erreur 
    float courantPD = (_config.kp * erreur) - (_config.kd * vitesseAngulaire);  //correcteur PD : proportionnel et dérivé

    SetCurrent(courantGravite + courantPD);//on envoie la somme des courants
}


void MoteurBrushless::PrintData() { 
    Logger::Log("Position actuelle du moteur: " + String(_vesc.data.pidPos));
    Logger::Log("RPM actuel du moteur: " + String(_vesc.data.rpm));
    Logger::Log("Température du moteur: " + String(_vesc.data.tempMotor));
    _vesc.printVescValues();
}


// Masse portée (kg) estimée à partir du courant, bras immobile. Ordre de grandeur : le poids du bras est inclus.
// brasDeLevierMetres : distance axe du moteur - charge. kt : couple par ampère (N.m/A).
float MoteurBrushless::EstimerChargeKg(float brasDeLevierMetres, float kt) const {
    // Couple moteur Tau = Kt * I (en N.m)
    // Force F = Tau / L (en N)
    // Masse = F / g (en kg), avec g ≈ 9.81 m/s²
    if (brasDeLevierMetres <= 0.001f) return 0.0f; // si le bras de levier est trop court, on l'assimile à 0

    float sinAngle = fabsf(sinf(Position() * DEG_TO_RAD)); //on calcule le sinus de l'angle pour praticiter pour la suite
    if (sinAngle < 0.15f) return 0.0f; // Bras quasi vertical (< 8.6°) : calcul non significatif

    float courant = fabsf(_vesc.data.avgMotorCurrent);//intensité du courant moyen 
    float couple = courant * kt; // N.m
    float chargeKg = couple / (brasDeLevierMetres * 9.81f * sinAngle); //Pour l'instant mis en cte, a changer si nécéssaire
    return chargeKg; //on retourne le poids
}

// Lit le VESC puis vérifie, dans l'ordre : la communication, les erreurs du VESC et l'encodeur.
// Retourne false si les mesures sont inutilisables. Bloque jusqu'à 100 ms si le VESC ne répond pas.
bool MoteurBrushless::Actualiser() {
    bool commOk = _vesc.getVescValues(_can_id); //indique si la communication avec le vesc est ok

    // Tolère jusqu'à ECHECS_COMM_MAX (3) pertes de trame consécutives avant de verrouiller
    if (!commOk) {
        if (Securite::SignalerComm(_can_id, false)) { //si on a pas une bonne communication avec le moteur
            ArretSecurite();//on stop le moteur
            Securite::Declencher(DEFAUT_COMM_VESC, _can_id); // verrouille le moteur avec un msg d'erreur
        }
        return false;
    }
    Securite::SignalerComm(_can_id, true);//si la communication est bonne

    if (_vesc.data.error != 0) {//s'il y a une erreur
        Logger::Log("ERREUR CRITIQUE : Défaut matériel VESC/Encodeur (ID: " + String(_can_id) + "), code = " + String(_vesc.data.error));
        ArretSecurite();//on arrete
        Securite::Declencher(DEFAUT_VESC, _can_id);//on verouille d'urgence
        return false;
    }

    if (!VerifierCoherenceEncodeur()) {//si la cohérence avec l'encodeur est mauvaise
        ArretSecurite();//on arrete
        Securite::Declencher(DEFAUT_ENCODEUR, _can_id); // on verouille
        return false;
    }

    return true;
}

// Détecte un saut d'angle impossible entre deux lectures (aimant décollé, faux contact)
bool MoteurBrushless::VerifierCoherenceEncodeur() {
    float posActuelle = _vesc.data.pidPos; //on prend la position (pas anatomique)

    if (!_positionInitialisee) { //si c'est la premiere position, on initialise dernierePosition
        _dernierePosition = posActuelle;
        _positionInitialisee = true;
        return true; //rien à comparer pour la première mesure
    }

    // Distance angulaire circulaire minimale (gère le passage 359° -> 0°)
    float variation = Securite::DistanceAngulaire(posActuelle, _dernierePosition); //Calcul de la variation d'angle avec la valeur précédente

    if (variation > DELTA_MAX_ANGLE) {//si la variation est plus grande que le delta max, c'est incohérent --> erreur
        Logger::Log("ERREUR : Saut d'angle encodeur sur VESC " + String(_can_id) +
                    " (" + String(_dernierePosition) + "° -> " + String(posActuelle) + "°)");
        return false;
    }

    _dernierePosition = posActuelle; //mesure valide : référence du prochain tour
    return true;
}

void MoteurBrushless::ArretSecurite() {
    // Mode SET_CURRENT à 0 A, le moteur est libre donc le bras n'est plus retenu.
    _vesc.setCurrent(0.0f, _can_id);//le courant dans le moteur est fixé à 0A
}

// Classe la température en NORMAL, ALERTE ou CRITIQUE.
// Hystérésis : après un état critique, le moteur doit redescendre à TEMP_REARMEMENT_MOTEUR pour en sortir.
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