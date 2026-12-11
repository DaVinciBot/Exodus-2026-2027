//TODO: Terminer de faire la fonction PrintData() pour afficher toutes les données du moteur et pas seulement la position, le RPM et la température du moteur.
// Déclaration de la classe MoteurBrushless pour pouvoir controller et avoir un retour d'information sur les moteurs brushless.

#pragma once
#include "config.h"
#include "pin.h"
#include "logger.h"
#include "VescUart.h"
#include <Arduino.h>
// État thermique d'un moteur, les valeurs sont envoyées telles quelles au site
enum EtatThermique : uint8_t { 
    THERMIQUE_NORMAL = 0,   // Température normale
    THERMIQUE_ALERTE = 1,   // Température >= TEMP_ALERTE_MOTEUR = alerte sur le site
    THERMIQUE_CRITIQUE = 2  // Température >= TEMP_CRITIQUE_MOTEUR  arrêt des moteurs qui sont verrouillés jusqu'à TEMP_REARMEMENT_MOTEUR
};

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
            if (TEMP_SIMULEE_MOTEUR >= 0.0f && _can_id == CAN_ID_TEMP_SIMULEE) return TEMP_SIMULEE_MOTEUR;
            return _vesc.data.tempMotor;
        }
        float GetVoltage() const { return _vesc.data.inpVoltage; } //renvoie l'intensité
        float GetPosition() const { return Position(); }// renvoie la position en degré 
        float GetRpm() const { return _vesc.data.rpm; } //renvoie le rpm
        float GetCurrent() const { return _vesc.data.avgMotorCurrent; } //renvoie le courrant
        float EstimerChargeKg(float brasDeLevierMetres = 0.35f, float kt = 0.1f) const; // Estimation de la charge portée en kg
        bool VerifierCoherenceEncodeur(); // Vérifie la cohérence de l'encodeur en comparant la position actuelle avec la position précédente et la variation maximale autorisée (DELTA_MAX_ANGLE)
        // valeur du bras de levier et de Kt pris arbitrairement, à ajuster selon les caractéristiques du moteur et du bras de levier.
        EtatThermique VerifierTemperature(); // Met à jour et retourne l'état thermique du moteur à partir de tempMotor (à appeler après Actualiser())
        EtatThermique GetEtatThermique() const { return _etatThermique; }
        void ArretSecurite(); // Coupe le couple du moteur (SET_CURRENT à 0 A) : le moteur devient libre et ne chauffe plus
        float GetTempMosfet() const { return _vesc.data.tempMosfet; }
        void ReinitialiserEncodeur() { _positionInitialisee = false; }
        
    private:
        VescUart _vesc; // Instance de la classe VescUart pour communiquer avec le VESC
        const int _can_id; // ID CAN du moteur pour les commandes relayées en communication CAN
        float _dernierePosition = 0.0f;   // Dernière position connue du moteur pour vérifier la cohérence de l'encodeur
        bool _positionInitialisee = false;  //vérifie si il existe une dernière position connue du moteur 
        EtatThermique _etatThermique = THERMIQUE_NORMAL; // Dernier état thermique calculé par VerifierTemperature()
        ConfigMoteur _config;
       float _anglePrecedent = 0.0f;
       unsigned long _dernierTempsMs = 0;
};