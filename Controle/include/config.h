//Fichier de configuration pour la déclaration des constantes utilisées dans le projet.
//Convention : toutes les constantes dans ce fichier sont écrites en minuscules 

// Comment lire ce fichier :
//  - extern : la constante est seulement annoncée ici, sa valeur se règle dans src/config.cpp.
//  - constexpr : la valeur est fixée ici et remplacée par le compilateur partout où elle est utilisée, sans occuper de RAM.
//  - #pragma region / endregion : repères pour replier les blocs dans VS Code, sans effet sur le programme.
#pragma once // Empêche d'inclure deux fois ce fichier dans un même .cpp
#include <stdint.h> // pour uint8_t, uint16_t, uint32_t (constantes de sécurité)
// Comportement général : mode de pilotage, seuil des capteurs de force, contrôle de l'encodeur et activation des logs.
#pragma region Paramètres Controle des capteurs et moteurs
extern bool mode_libre; // par défaut en mode pas libre
extern const int sensibilite_capteur_force; // sensibilité des capteurs de force
extern const float DELTA_MAX_ANGLE; // Variation maximale de l'angle du moteur entre deux mesures consécutives (en degrés)
extern bool logs_actifs; // Active ou désactive tous les logs du projet 
#pragma endregion

// Seuils de température des moteurs, utilisés par MoteurBrushless::VerifierTemperature() (moteur.cpp).
// Le seuil de réarmement est bien plus bas que le seuil d'arrêt (hystérésis) : le moteur doit vraiment refroidir avant
// de repartir, sinon il surchaufferait de nouveau presque aussitôt.
#pragma region Sécurité thermique des moteurs
extern const float TEMP_ALERTE_MOTEUR;     // Température (°C) à partir de laquelle une alerte est affichée sur le site
extern const float TEMP_CRITIQUE_MOTEUR;   // Température (°C) à partir de laquelle TOUS les moteurs sont arrêtés
extern const float TEMP_REARMEMENT_MOTEUR; // Température (°C) en dessous de laquelle l'arrêt critique est levé (doit être < TEMP_ALERTE_MOTEUR)
extern const float TEMP_SIMULEE_MOTEUR;    // TEST : température forcée (°C) pour le moteur CAN_ID_TEMP_SIMULEE, -1 = désactivé (valeur réelle du capteur)
extern const int CAN_ID_TEMP_SIMULEE;      // TEST : ID CAN du moteur dont la température est simulée
#pragma endregion

// Réseau Wi-Fi créé par l'ESP32 lui-même (point d'accès) : il fonctionne sans box ni Internet.
#pragma region Paramètres du WiFi
extern const char* ssid;       // Nom du réseau Wi-Fi
extern const char* password; // Mot de passe du réseau Wi-Fi
#pragma endregion

// Adresse de chaque VESC. L'ESP32 n'est relié en UART qu'au VESC maître (ID 0), qui transmet sur le bus CAN les trames
// destinées aux VESC 1, 2 et 3.
#pragma region CAN ID moteur Brushless
extern const int can_id_moteur_coude_droit; // ID pour le moteur du coude droit
extern const int can_id_moteur_coude_gauche; // ID pour le moteur du coude gauche
extern const int can_id_moteur_epaule_droit; // ID pour le moteur de l'épaule droite
extern const int can_id_moteur_epaule_gauche; // ID pour le moteur de l'épaule gauche
#pragma endregion

// Réglages du module Securite (securite.cpp) : communication, watchdog, bus I2C, température des MOSFET et batterie.
// MOSFET = transistors de puissance du VESC, qui découpent le courant envoyé au moteur.
#pragma region Paramètres de sécurité
constexpr uint8_t  SECU_NB_MOTEURS_MAX = 4;         // Nombre de moteurs surveillés au maximum
constexpr uint8_t  ECHECS_COMM_MAX = 3;             // Échecs de communication consécutifs tolérés avant arrêt (3 x 20 ms = 60 ms)
constexpr uint32_t TIMEOUT_WATCHDOG_S = 1;          // Reset de l'ESP32 si loop() est bloquée plus longtemps, c'est en secondes
constexpr uint16_t TIMEOUT_I2C_MS = 10;             // Durée maximale d'une transaction I2C en ms
constexpr bool     VERROU_AU_DEMARRAGE = false;     // true = verrouillé à chaque démarrage (réarmement obligatoire). Mettre à true quand /reset existera sur le site

constexpr float TEMP_ALERTE_MOSFET = 75.0f;         // Alerte (°C) des transistors du VESC
constexpr float TEMP_CRITIQUE_MOSFET = 85.0f;       // Arrêt (°C) des transistors du VESC
constexpr float TEMP_REARMEMENT_MOSFET = 65.0f;     // L'état critique reste verrouillé tant que les MOSFET ne sont pas redescendus sous cette valeur

constexpr float TENSION_BATTERIE_VIDE = 19.8f;      // LiPo 6S à 3,3 V/cellule = 0 %
constexpr float TENSION_BATTERIE_PLEINE = 25.2f;    // LiPo 6S à 4,2 V/cellule = 100 %
constexpr float POURCENT_BATTERIE_ALERTE = 20.0f;   // Alerte batterie faible (%)
constexpr float POURCENT_BATTERIE_CRITIQUE = 5.0f;  // Coupure (%) imposée par le CDC
constexpr uint32_t DUREE_BATTERIE_CRITIQUE_MS = 2000; // La tension doit rester sous le seuil critique pendant cette durée (évite les fausses coupures dues aux chutes de tension sous effort)
constexpr float TENSION_MIN_BATTERIE_PRESENTE = 5.0f; // En dessous : pas de batterie (ESP32 alimenté par USB), on ne surveille pas
#pragma endregion