// Ce fichier contient les pages HTML stockées en mémoire flash pour économiser la RAM ainsi que l'ensemble des définitions de la classe Web
// TODO: rendre le site dynamique en y affichant les infos de l'Exodus en temps réel et  graphique du poids porté par l'exosquellette sur chaque bras, ainsi que le niveau de charge, le temps de fonctionnement restant, etc... avec chart.js

// https://www.w3schools.com/js/js_graphics.asp

#pragma once

#include "logger.h"
#include <WebServer.h>
#include <LittleFS.h>
#include "config.h"

// Mesures envoyées au site (les six premières : coude droit uniquement)
struct TelemetrieMoteur {
    float tempMotor; // °C
    float inpVoltage; // V
    float angle; // degrés
    float rpm; // tours électriques/min (à diviser par 21)
    float current; // A
    float chargeKg; // kg (estimation)
    uint8_t etatThermique; // 0 = normal, 1 = alerte, 2 = critique => voir EtatThermique dans moteur.h (état le plus grave des 4 moteurs)
    float tempMax;             // Température du moteur le plus chaud (°C)
    uint8_t moteurLePlusChaud; // Index dans tousLesMoteurs[] (main.cpp) : 0 = coude droit, 1 = coude gauche, 2 = épaule droite, 3 = épaule gauche
};

// Fonction pour mettre à jour la télémétrie depuis la boucle principale
void setTelemetrieMoteur(const TelemetrieMoteur& data);
TelemetrieMoteur getTelemetrieMoteur();

// Site de contrôle, exécuté sur le Core 0. Ne communique jamais directement avec les VESC.
class Web {
    public :
        Web(); // constructeur de la classe Web pour le serveur web en mode AP
        static void tacheServeurWebStatic(void* parameter); // fonction statique pour lancer la tâche du serveur web en mode AP

    private :
        WebServer server; // instance de la classe WebServer pour gérer le serveur web
        const char* _ssid = ssid; // Nom du réseau Wi-Fi pour le mode AP
        const char* _password = password; // Mot de passe du réseau Wi-Fi pour le mode AP
        void tacheServeurWeb(); // fonction pour la tâche du serveur web en mode AP
};