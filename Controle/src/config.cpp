//Fichier de configuration pour la définition des constantes utilisées dans le projet.
// Fonctionnement : c'est ici que se règlent les valeurs (config.h ne fait que les déclarer, sauf les constexpr).
// Le fichier contient les réglages généraux, les réglages de chaque articulation, puis la création des 4 moteurs.

#include "config.h"
#include "main.h"
#include "moteur.h"

bool logs_actifs = true; // Active ou désactive tous les logs du projet

#pragma region Paramètres Controle des capteurs et moteurs
bool mode_libre = false; // par défaut en mode libre
const int sensibilite_capteur_force = 25; // sensibilité des capteurs de force
const float DELTA_MAX_ANGLE = 25.0f; // Variation maximale de l'angle du moteur entre deux mesures consécutives (en degrés)
#pragma endregion

#pragma region Sécurité thermique des moteurs
// Valeurs à adapter selon les caractéristiques des moteurs et les besoins du projet
const float TEMP_ALERTE_MOTEUR = 70.0f;     // Alerte sur le site
const float TEMP_CRITIQUE_MOTEUR = 90.0f;   // Arrêt de tous les moteurs
const float TEMP_REARMEMENT_MOTEUR = 60.0f; // L'arrêt reste verrouillé tant que le moteur n'est pas redescendu sous cette valeur

// TEST UNIQUEMENT 
// Remettre à -1.0f après les tests, sinon le vrai capteur est ignoré pour ce moteur
const float TEMP_SIMULEE_MOTEUR = -1.0f;
const int CAN_ID_TEMP_SIMULEE = 0;
#pragma endregion

#pragma region Paramètres du WiFi
const char* ssid = "Exodus";       // Nom du réseau Wi-Fi
const char* password = "Exodus26"; // Mot de passe du réseau Wi-Fi
#pragma endregion

// Garder le même ordre que tousLesMoteurs[] (main.cpp) et NOMS_MOTEURS (index.html)
#pragma region CAN ID moteur Brushless
const int can_id_moteur_coude_droit = 0; // ID pour le moteur du coude droit
const int can_id_moteur_coude_gauche = 1; // ID pour le moteur du coude gauche
const int can_id_moteur_epaule_droit = 2; // ID pour le moteur de l'épaule droite
const int can_id_moteur_epaule_gauche = 3; // ID pour le moteur de l'épaule gauche
#pragma endregion



// --- Configurations mécaniques individuelles ---
// Reste à calibrer : offsetZeroDeg, kGraviteBras et kGraviteCharge
ConfigMoteur cfgEpauleDroit = {
    1,      // sensMoteur (+1 droite, -1 gauche)
    0.0f,   // offsetZeroDeg (angle brut VESC bras vertical vers le bas)
    -15.0f, // angleMinDeg (butée basse anatomique en °)
    140.0f, // angleMaxDeg (butée haute anatomique en °)
    5.0f,   // courantMax (limite de sécurité en A - à monter progressivement)
    0.0f,   // kGraviteBras (courant A pour porter le bras seul à 90°)
    0.0f,   // kGraviteCharge (courant A/kg à 90°)
    0.15f,  // kp (gain proportionnel PD)
    0.01f,  // kd (gain dérivé PD)
    0.4f,   // kpButee (raideur du ressort virtuel en butée)
    0.5f,   // zoneMorte (seuil minimal capteur d'effort)
    1.0f    // facteurAssistance
};

ConfigMoteur cfgEpauleGauche = {
    -1,     // sensMoteur inversé pour la symétrie gauche
    0.0f,   // offsetZeroDeg (propre à l'encodeur gauche)
    -15.0f, // angleMinDeg
    140.0f, // angleMaxDeg
    5.0f,   // courantMax
    0.0f,   // kGraviteBras
    0.0f,   // kGraviteCharge
    0.15f,  // kp
    0.01f,  // kd
    0.4f,   // kpButee
    0.5f,   // zoneMorte
    1.0f    // facteurAssistance
};

ConfigMoteur cfgCoudeDroit = {
    1,      // sensMoteur
    0.0f,   // offsetZeroDeg
    0.0f,   // angleMinDeg
    130.0f, // angleMaxDeg
    3.0f,   // courantMax (plus faible que l'épaule)
    0.0f,   // kGraviteBras
    0.0f,   // kGraviteCharge
    0.10f,  // kp
    0.008f, // kd
    0.3f,   // kpButee
    0.3f,   // zoneMorte
    0.8f    // facteurAssistance
};

ConfigMoteur cfgCoudeGauche = {
    -1,     // sensMoteur inversé pour la symétrie gauche
    0.0f,   // offsetZeroDeg
    0.0f,   // angleMinDeg
    130.0f, // angleMaxDeg
    3.0f,   // courantMax
    0.0f,   // kGraviteBras
    0.0f,   // kGraviteCharge
    0.10f,  // kp
    0.008f, // kd
    0.3f,   // kpButee
    0.3f,   // zoneMorte
    0.8f    // facteurAssistance
};

// --- Instanciation des 4 moteurs ---
MoteurBrushless MoteurCoudeDroit(can_id_moteur_coude_droit, cfgCoudeDroit);
MoteurBrushless MoteurCoudeGauche(can_id_moteur_coude_gauche, cfgCoudeGauche);
MoteurBrushless MoteurEpauleDroit(can_id_moteur_epaule_droit, cfgEpauleDroit);
MoteurBrushless MoteurEpauleGauche(can_id_moteur_epaule_gauche, cfgEpauleGauche);