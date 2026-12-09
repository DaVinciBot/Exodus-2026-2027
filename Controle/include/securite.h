// Regroupe le verrou d'arrêt d'urgence, le démarrage verrouillé après un reset anormal, la tolérance aux pertes de
// communication VESC, les surveillances MOSFET / batterie, la distance angulaire circulaire, le watchdog et le timeout I2C.
// Tout ce qui est ici concerne le système entier (donc pas qu'un seul composant)
// Ex : LA Temp d'un moteur reste dans moteur.cpp, mais si elle dépasse la TEMP_CRITIQUE_MOTEUR, c'est Securite qui va déclencher l'arrêt d'urgence et le verrouillage du système.
// Toutes les fonctions sont statiques (comme Logger) : on écrit Securite::Declencher(...), sans créer d'objet.

#pragma once
#include <Arduino.h>
#include "moteur.h" // pour EtatThermique

#pragma region Paramètres de sécurité
// A déplacer dans config.h / config.cpp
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

// Cause de l'arrêt d'urgence (envoyée telle quelle au site web)
enum CodeDefaut : uint8_t {
    DEFAUT_AUCUN = 0,
    DEFAUT_COMM_VESC,          // Plus de réponse d'un VESC (après ECHECS_COMM_MAX essais)
    DEFAUT_VESC,               // Le VESC signale une erreur matérielle (data.error != 0)
    DEFAUT_ENCODEUR,           // Saut d'angle incohérent de l'encodeur
    DEFAUT_SURCHAUFFE_MOTEUR,  // Température moteur critique
    DEFAUT_SURCHAUFFE_MOSFET,  // Température des transistors du VESC critique
    DEFAUT_BATTERIE,           // Batterie sous le seuil critique
    DEFAUT_BUTEE,              // Dépassement de butée angulaire
    DEFAUT_ARRET_WEB,          // Arrêt d'urgence demandé depuis le site
    DEFAUT_RESET_ANORMAL,      // L'ESP32 a redémarré après un plantage, un watchdog ou une chute de tension
    DEFAUT_DEMARRAGE           // Démarrage normal avec VERROU_AU_DEMARRAGE = true
};

enum EtatBatterie : uint8_t {
    BATTERIE_OK = 0,
    BATTERIE_FAIBLE = 1,    // Sous POURCENT_BATTERIE_ALERTE, ou sous le seuil critique depuis moins de DUREE_BATTERIE_CRITIQUE_MS
    BATTERIE_CRITIQUE = 2,  // Sous POURCENT_BATTERIE_CRITIQUE depuis au moins DUREE_BATTERIE_CRITIQUE_MS
    BATTERIE_ABSENTE = 3    // Tension < TENSION_MIN_BATTERIE_PRESENTE (alimentation USB seule)
};

class Securite {
    public:
        // --- Démarrage ---
        static void Init();                       // À appeler au début de setup() : lit la cause du dernier reset et verrouille si besoin
        static void InitWatchdog();               // À appeler à la fin de setup() : reset de l'ESP32 si loop() gèle plus de TIMEOUT_WATCHDOG_S
        static void NourrirWatchdog();            // À appeler à chaque tour de loop(), sur tous les chemins (y compris les return)
        static void InitI2C(int pinSda, int pinScl); // Démarre le bus I2C avec un timeout de TIMEOUT_I2C_MS

        // --- Verrou d'arrêt d'urgence ---
        static void Declencher(CodeDefaut code, int8_t moteur = -1); // Verrouille le système ; seule la première cause est conservée
        static bool EstVerrouille();
        static CodeDefaut GetDefaut();
        static int8_t GetMoteurEnDefaut();        // Index du moteur en défaut dans tousLesMoteurs[], -1 si aucun
        static const char* NomDefaut(CodeDefaut code);
        static void DemanderReset();              // Appelé par le site (core 0) : le réarmement est traité dans loop()
        static bool TraiterDemandeReset(bool conditionsOk); // Appelé dans loop() (core 1) : réarme si demandé ET conditionsOk. Retourne true si réarmé

        // --- Surveillances ---
        static bool SignalerComm(uint8_t moteur, bool communicationOk); // Retourne true quand le défaut est confirmé (ECHECS_COMM_MAX échecs consécutifs)
        static EtatThermique VerifierMosfet(uint8_t moteur, float tempMosfet); // Même principe que la température moteur, on utilise _vesc.data.tempMosfet natif.
        static EtatBatterie SurveillerBatterie(float tension);
        static uint8_t PourcentageBatterie(float tension); // 0 à 100 %
        static float DistanceAngulaire(float a, float b);  // Écart minimal entre deux angles en degrés (gère le passage 359° -> 0°)

    private:
        static portMUX_TYPE _mux;                 // Protège les variables partagées entre les deux cœurs
        static volatile bool _verrouille;
        static volatile CodeDefaut _defaut;
        static volatile int8_t _moteurEnDefaut;
        static volatile bool _demandeReset;
        static uint8_t _echecsComm[SECU_NB_MOTEURS_MAX];
        static EtatThermique _etatMosfet[SECU_NB_MOTEURS_MAX];
        static EtatBatterie _etatBatterie;
        static bool _sousSeuilCritique;
        static uint32_t _debutSousSeuilMs;
};
