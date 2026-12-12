//TODO: Terminer de faire la fonction PrintData() pour afficher toutes les données du moteur et pas seulement la position, le RPM et la température du moteur.
// Déclaration de la classe MoteurBrushless pour pouvoir controller et avoir un retour d'information sur les moteurs brushless.

#pragma once          // Empêche d'inclure deux fois ce fichier dans un même .cpp
#include "config.h"   // Seuils de sécurité (températures, saut d'angle maximal)
#include "pin.h"      // Broches RXD2 et TXD2 de la liaison avec les VESC
#include "logger.h"   // Messages sur le port série
#include "VescUart.h" // Dialogue avec les VESC (copie locale modifiée, dans lib/VescUart)
#include <Arduino.h>  // Fonctions et types Arduino (String, Serial, millis, constrain...)
// État thermique d'un moteur, les valeurs sont envoyées telles quelles au site
enum EtatThermique : uint8_t { 
    THERMIQUE_NORMAL = 0,   // Température normale
    THERMIQUE_ALERTE = 1,   // Température >= TEMP_ALERTE_MOTEUR = alerte sur le site
    THERMIQUE_CRITIQUE = 2  // Température >= TEMP_CRITIQUE_MOTEUR  arrêt des moteurs qui sont verrouillés jusqu'à TEMP_REARMEMENT_MOTEUR
};

// Réglages propres à UNE articulation, remplis dans config.cpp (cfgCoudeDroit, cfgEpauleGauche...).
// Repère anatomique : 0° = bras pendant le long du corps, l'angle augmente quand le bras se plie ou se lève.
// Le couple d'un moteur brushless est proportionnel à son courant (C = Kt x I) : limiter le courant, c'est limiter l'effort.
struct ConfigMoteur {
    int8_t sensMoteur;         // +1 (droite) ou -1 (gauche)
    float offsetZeroDeg;       // Angle brut VESC bras vertical vers le bas (0° réel)
    float angleMinDeg;         // Butée basse anatomique
    float angleMaxDeg;         // Butée haute anatomique
    float courantMax;          // Limite de sécurité en Ampères
    float kGraviteBras;        // Courant (A) pour porter le bras seul à 90°
    float kGraviteCharge;      // Courant additionnel par kg (A/kg) à 90°
    float kp;                  // Gain P (A / degré)
    float kd;                  // Gain D (A / (degré/s))
    float kpButee;             // Raideur de la butée virtuelle (A / degré)
    float zoneMorte;           // Seuil minimal capteur externe
    float facteurAssistance;   // Gain d'amplification de l'effort
};

// Pilote d'une articulation : un objet = un moteur brushless (LA8308 KV90), son variateur VESC et son encodeur magnétique MT6701.
// Le VESC ne reçoit que des consignes de courant, donc de couple. À 0 A, le moteur est en roue libre : le bras n'est plus
// retenu et peut être bougé à la main.
// Deux repères à ne pas confondre :
//  - anatomique (Position(), SetCurrent()) : positif = flexion / élévation, identique à droite et à gauche ;
//  - moteur (_vesc) : sens de rotation réel, inversé à gauche où les moteurs sont montés en miroir (sensMoteur = -1).
// À chaque tour de loop() : d'abord Actualiser(), puis les fonctions Get...(), enfin une commande.
// Les fonctions Get...() n'interrogent pas le VESC, elles renvoient la dernière mesure reçue par Actualiser(). Unités : °C, V, A,
// degrés, et eRPM pour la vitesse (tours électriques, à diviser par les 21 paires de pôles pour obtenir les tr/min du moteur).
// À utiliser uniquement depuis le Core 1 : rien ne protège Serial2 si les deux cœurs parlaient aux VESC en même temps.
class MoteurBrushless {
    public:
        MoteurBrushless(int can_id, const ConfigMoteur& config);//Iniialisation du moteur avec son ID CAN
        void Init(); // Initialisation de la communication série avec le VESC (Serial2)
        void Stop(); // Arrête le moteur et affiche la position actuelle du moteur
        void CompenserGravite(float masseChargeKg = 0.0f);// Mode qui compense seulement les poids
        void MaintenirPosition(float angleCibleDeg, float masseChargeKg = 0.0f); //maintient les moteurs en position
        float Position() const; // Retourne la position actuelle du moteur en degrés
        void SetCurrent(float courantAnatomique); //commande le courant du moteur
        void PrintData(); // Affiche les données actuelles du moteur (position, RPM, température, etc.)
        float CalculerCourantButee(float posActuelle) const; // Calcule le courant à appliquer si on dépasse les limites angulaires
        bool Actualiser(); //Fonction pour actualiser les données de l'encodeur une seule fois par boucle et stopper si aucune information
        float GetTempMotor() const { // Température du moteur, ou température simulée si le mode test est activé pour ce moteur (cf. config.cpp)
            if (TEMP_SIMULEE_MOTEUR >= 0.0f && _can_id == CAN_ID_TEMP_SIMULEE) return TEMP_SIMULEE_MOTEUR; // Mode test : le vrai capteur est ignoré
            return _vesc.data.tempMotor; // Cas normal : température mesurée par le VESC (°C)
        }
        float GetVoltage() const { return _vesc.data.inpVoltage; } //renvoie la tension
        float GetPosition() const { return Position(); }// renvoie la position en degré 
        float GetRpm() const { return _vesc.data.rpm; } //renvoie le rpm
        float GetCurrent() const { return _vesc.data.avgMotorCurrent; } //renvoie le courrant
        float EstimerChargeKg(float brasDeLevierMetres = 0.35f, float kt = 0.1f) const; // Estimation de la charge portée en kg
        bool VerifierCoherenceEncodeur(); // Vérifie la cohérence de l'encodeur en comparant la position actuelle avec la position précédente et la variation maximale autorisée (DELTA_MAX_ANGLE)
        // valeur du bras de levier et de Kt pris arbitrairement, à ajuster selon les caractéristiques du moteur et du bras de levier.
        EtatThermique VerifierTemperature(); // Met à jour et retourne l'état thermique du moteur à partir de tempMotor (à appeler après Actualiser())
        EtatThermique GetEtatThermique() const { return _etatThermique; } // Dernier état calculé par VerifierTemperature(), sans le recalculer
        void ArretSecurite(); // Coupe le couple du moteur (SET_CURRENT à 0 A) : le moteur devient libre et ne chauffe plus
        float GetTempMosfet() const { return _vesc.data.tempMosfet; } // Température des transistors de puissance du VESC (°C)
        void ReinitialiserEncodeur() { _positionInitialisee = false; } // Oublie la dernière position : la prochaine mesure devient la référence (appelée après un réarmement)
        
    private:
        VescUart _vesc; // Instance de la classe VescUart pour communiquer avec le VESC
        const int _can_id; // ID CAN du moteur pour les commandes relayées en communication CAN
        float _dernierePosition = 0.0f;   // Dernière position connue du moteur pour vérifier la cohérence de l'encodeur
        bool _positionInitialisee = false;  //vérifie si il existe une dernière position connue du moteur 
        EtatThermique _etatThermique = THERMIQUE_NORMAL; // Dernier état thermique calculé par VerifierTemperature()
        ConfigMoteur _config;             // Copie des réglages de l'articulation (sens, butées, gains...)
       float _anglePrecedent = 0.0f;      // Angle du calcul précédent (°), pour calculer la vitesse dans MaintenirPosition()
       unsigned long _dernierTempsMs = 0; // Instant du calcul précédent (ms), pour mesurer le temps écoulé dans MaintenirPosition()
};