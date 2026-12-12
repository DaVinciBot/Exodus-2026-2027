// Regroupe le verrou d'arrêt d'urgence, le démarrage verrouillé après un reset anormal, la tolérance aux pertes de
// communication VESC, les surveillances MOSFET / batterie, la distance angulaire circulaire, le watchdog et le timeout I2C.
// Tout ce qui est ici concerne le système entier (donc pas qu'un seul composant)
// Ex : LA Temp d'un moteur reste dans moteur.cpp, mais si elle dépasse la TEMP_CRITIQUE_MOTEUR, c'est Securite qui va déclencher l'arrêt d'urgence et le verrouillage du système.
// Toutes les fonctions sont statiques (comme Logger) : on écrit Securite::Declencher(...), sans créer d'objet.

#pragma once
#include <Arduino.h>
#include "moteur.h" // pour EtatThermique
#include "config.h" // pour les constantes de sécurité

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

// État de la batterie LiPo 6S
enum EtatBatterie : uint8_t {
    BATTERIE_OK = 0,
    BATTERIE_FAIBLE = 1,    // Sous POURCENT_BATTERIE_ALERTE, ou sous le seuil critique depuis moins de DUREE_BATTERIE_CRITIQUE_MS
    BATTERIE_CRITIQUE = 2,  // Sous POURCENT_BATTERIE_CRITIQUE depuis au moins DUREE_BATTERIE_CRITIQUE_MS
    BATTERIE_ABSENTE = 3    // Tension < TENSION_MIN_BATTERIE_PRESENTE (alimentation USB seule)
};



// Bilan thermique des moteurs, rempli par VerifierSysteme() et envoyé au site
struct BilanSecurite {
    EtatThermique etatThermique = THERMIQUE_NORMAL;
    float tempMax = -1000.0f;
    uint8_t moteurLePlusChaud = 0;
};

// Au premier défaut grave, les moteurs restent à 0 A jusqu'à un réarmement depuis le site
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
        static bool VerifierSysteme(MoteurBrushless* const moteurs[], uint8_t nbMoteurs, BilanSecurite& bilan); // Contrôle complet, true = moteurs pilotables

// À ajouter dans class Securite (section public:) :
    private:
        static portMUX_TYPE _mux;                 // Protège les variables partagées entre les deux cœurs
        // volatile : variables modifiables par l'autre cœur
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
