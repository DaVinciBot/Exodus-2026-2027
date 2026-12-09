// Déclaration de la classe Logger pour débugger facilement le projet.

#pragma once
#include <atomic>
#include <Arduino.h>

class Logger {
public:
    static void Log(const String &message);
    static void SetActif(bool actif);   // Active ou désactive tous les logs du projet
    static bool EstActif();             // Retourne true si les logs sont activés, false sinon

private:
    static std::atomic_flag disponible;
    static volatile bool _actif;
};