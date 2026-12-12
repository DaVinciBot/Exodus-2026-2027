//Fichier qui permet de faire du logging en affichant l'id du core qui affiche le message, pour faciliter le débuggage, vu qu'on utilise les deux cores de l'ESP32 pour faire tourner le projet.
// Fonctionnement : Log() affiche un message sur le port série, SetActif() active ou coupe tous les logs,
// EstActif() dit s'ils sont activés. Le verrou "disponible" empêche les deux cœurs d'écrire en même temps.

#include "logger.h"

std::atomic_flag Logger::disponible = ATOMIC_FLAG_INIT;
volatile bool Logger::_actif = true; // Activé par défaut au démarrage, piloté ensuite par config.cpp / Web

void Logger::SetActif(bool actif) {
    _actif = actif;
}

bool Logger::EstActif() {
    return _actif;
}

void Logger::Log(const String &message) {
    if (!_actif) {
        return; // Sortie immédiate : aucun blocage UART si les logs sont désactivés
    }

    // Attend que l'autre cœur ait fini d'écrire
    while (disponible.test_and_set()) {
        yield();
    }

    int coreID = xPortGetCoreID();
    Serial.print("[Core ");
    Serial.print(coreID);
    Serial.print("] ");
    Serial.println(message);

    disponible.clear(); // Libère le verrou
}