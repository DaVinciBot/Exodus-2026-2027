// Implémentation du module de sécurité (voir securite.h)

#include "securite.h"
#include "logger.h"
#include <esp_system.h>
#include <esp_task_wdt.h>
#include <Wire.h>

portMUX_TYPE Securite::_mux = portMUX_INITIALIZER_UNLOCKED;
volatile bool Securite::_verrouille = false;
volatile CodeDefaut Securite::_defaut = DEFAUT_AUCUN;
volatile int8_t Securite::_moteurEnDefaut = -1;
volatile bool Securite::_demandeReset = false;
uint8_t Securite::_echecsComm[SECU_NB_MOTEURS_MAX] = {0};
EtatThermique Securite::_etatMosfet[SECU_NB_MOTEURS_MAX] = {THERMIQUE_NORMAL, THERMIQUE_NORMAL, THERMIQUE_NORMAL, THERMIQUE_NORMAL};
EtatBatterie Securite::_etatBatterie = BATTERIE_OK;
bool Securite::_sousSeuilCritique = false;
uint32_t Securite::_debutSousSeuilMs = 0;

#pragma region Démarrage

void Securite::Init() {
    esp_reset_reason_t raison = esp_reset_reason();

    // Reset anormal : le système ne doit jamais repartir seul, il faut un réarmement humain
    if (raison == ESP_RST_PANIC || raison == ESP_RST_INT_WDT || raison == ESP_RST_TASK_WDT ||
        raison == ESP_RST_WDT || raison == ESP_RST_BROWNOUT) {
        Logger::Log("SECURITE : redémarrage anormal détecté (cause " + String((int)raison) + "), système verrouillé");
        Declencher(DEFAUT_RESET_ANORMAL);
    }
    else if (VERROU_AU_DEMARRAGE) {
        Declencher(DEFAUT_DEMARRAGE);
    }
}

void Securite::InitWatchdog() {
    // Le core Arduino a déjà démarré le watchdog (5 s) : cet appel change seulement le délai.
    // panic = true -> reset de l'ESP32 si loop() ne nourrit plus le watchdog.
    // ATTENTION : un reset de l'ESP32 ne coupe PAS les VESC, c'est le timeout réglé dans VESC Tool qui les arrête.
    esp_err_t err = esp_task_wdt_init(TIMEOUT_WATCHDOG_S, true);
    if (err == ESP_OK) {
        err = esp_task_wdt_add(NULL); // NULL = la tâche courante, c'est-à-dire loop() sur le core 1
    }
    if (err == ESP_OK) {
        Logger::Log("Watchdog actif (" + String(TIMEOUT_WATCHDOG_S) + " s) sur loop()");
    } else {
        Logger::Log("ERREUR : impossible d'activer le watchdog (code " + String((int)err) + ")");
    }
}

void Securite::NourrirWatchdog() {
    esp_task_wdt_reset();
}

void Securite::InitI2C(int pinSda, int pinScl) {
    Wire.begin(pinSda, pinScl);
    Wire.setTimeOut(TIMEOUT_I2C_MS); // Un capteur débranché ne bloque plus le core 1 qu'au maximum TIMEOUT_I2C_MS
    Logger::Log("Bus I2C démarré (SDA " + String(pinSda) + ", SCL " + String(pinScl) + ", timeout " + String(TIMEOUT_I2C_MS) + " ms)");
}

#pragma endregion

#pragma region Verrou d'arrêt d'urgence

void Securite::Declencher(CodeDefaut code, int8_t moteur) {
    bool premiereCause = false;

    portENTER_CRITICAL(&_mux);
    if (!_verrouille) { // On garde la première cause : c'est elle qui explique l'arrêt
        _verrouille = true;
        _defaut = code;
        _moteurEnDefaut = moteur;
        premiereCause = true;
    }
    portEXIT_CRITICAL(&_mux);

    if (premiereCause) { // Log en dehors de la section critique (Serial et String ne doivent pas y être utilisés)
        Logger::Log("ARRET D'URGENCE : " + String(NomDefaut(code)) +
                    (moteur >= 0 ? " (moteur " + String(moteur) + ")" : String("")));
    }
}

bool Securite::EstVerrouille() {
    return _verrouille;
}

CodeDefaut Securite::GetDefaut() {
    return _defaut;
}

int8_t Securite::GetMoteurEnDefaut() {
    return _moteurEnDefaut;
}

const char* Securite::NomDefaut(CodeDefaut code) {
    switch (code) {
        case DEFAUT_AUCUN:             return "Aucun défaut";
        case DEFAUT_COMM_VESC:         return "Perte de communication VESC";
        case DEFAUT_VESC:              return "Défaut matériel VESC";
        case DEFAUT_ENCODEUR:          return "Saut d'angle encodeur";
        case DEFAUT_SURCHAUFFE_MOTEUR: return "Surchauffe moteur";
        case DEFAUT_SURCHAUFFE_MOSFET: return "Surchauffe MOSFET VESC";
        case DEFAUT_BATTERIE:          return "Batterie critique";
        case DEFAUT_BUTEE:             return "Dépassement de butée";
        case DEFAUT_ARRET_WEB:         return "Arrêt d'urgence demandé depuis le site";
        case DEFAUT_RESET_ANORMAL:     return "Redémarrage anormal de l'ESP32";
        case DEFAUT_DEMARRAGE:         return "Démarrage : réarmement nécessaire";
    }
    return "Défaut inconnu";
}

void Securite::DemanderReset() {
    _demandeReset = true;
}

bool Securite::TraiterDemandeReset(bool conditionsOk) {
    bool demande;
    portENTER_CRITICAL(&_mux);
    demande = _demandeReset;
    _demandeReset = false;
    portEXIT_CRITICAL(&_mux);

    if (!demande) return false;

    if (!conditionsOk) { // Ex : moteur encore trop chaud, VESC toujours muet, batterie vide
        Logger::Log("Réarmement REFUSÉ : les conditions de sécurité ne sont pas réunies");
        return false;
    }

    portENTER_CRITICAL(&_mux);
    _verrouille = false;
    _defaut = DEFAUT_AUCUN;
    _moteurEnDefaut = -1;
    portEXIT_CRITICAL(&_mux);

    for (uint8_t i = 0; i < SECU_NB_MOTEURS_MAX; i++) _echecsComm[i] = 0;
    _sousSeuilCritique = false;

    Logger::Log("Système réarmé");
    return true;
}

#pragma endregion

#pragma region Surveillances

bool Securite::SignalerComm(uint8_t moteur, bool communicationOk) {
    if (moteur >= SECU_NB_MOTEURS_MAX) return !communicationOk;

    if (communicationOk) {
        _echecsComm[moteur] = 0;
        return false;
    }
    if (_echecsComm[moteur] < 255) _echecsComm[moteur]++;
    return _echecsComm[moteur] >= ECHECS_COMM_MAX;
}

EtatThermique Securite::VerifierMosfet(uint8_t moteur, float tempMosfet) {
    if (moteur >= SECU_NB_MOTEURS_MAX) return THERMIQUE_NORMAL;

    EtatThermique precedent = _etatMosfet[moteur];
    EtatThermique etat;

    if (tempMosfet >= TEMP_CRITIQUE_MOSFET) {
        etat = THERMIQUE_CRITIQUE;
    }
    else if (precedent == THERMIQUE_CRITIQUE && tempMosfet > TEMP_REARMEMENT_MOSFET) {
        etat = THERMIQUE_CRITIQUE; // hystérésis : reste critique tant que pas assez refroidi
    }
    else if (tempMosfet >= TEMP_ALERTE_MOSFET) {
        etat = THERMIQUE_ALERTE;
    }
    else {
        etat = THERMIQUE_NORMAL;
    }

    _etatMosfet[moteur] = etat;
    if (etat != precedent) {
        static const char* noms[] = {"NORMAL", "ALERTE", "CRITIQUE"};
        Logger::Log("Etat thermique MOSFET moteur " + String(moteur) + " : " + noms[precedent] + " -> " + noms[etat] +
                    " (" + String(tempMosfet, 1) + " °C)");
    }
    return etat;
}

static float tensionPourPourcentage(float pourcent) {
    return TENSION_BATTERIE_VIDE + (pourcent / 100.0f) * (TENSION_BATTERIE_PLEINE - TENSION_BATTERIE_VIDE);
}

EtatBatterie Securite::SurveillerBatterie(float tension) {
    EtatBatterie precedent = _etatBatterie;
    EtatBatterie etat;

    if (tension < TENSION_MIN_BATTERIE_PRESENTE) {
        _sousSeuilCritique = false;
        etat = BATTERIE_ABSENTE;
    }
    else if (tension < tensionPourPourcentage(POURCENT_BATTERIE_CRITIQUE)) {
        // On ne coupe que si la tension reste basse pendant DUREE_BATTERIE_CRITIQUE_MS :
        // une chute brève pendant un effort (charge de 10 kg) ne doit pas faire lâcher le bras
        if (!_sousSeuilCritique) {
            _sousSeuilCritique = true;
            _debutSousSeuilMs = millis();
        }
        etat = (millis() - _debutSousSeuilMs >= DUREE_BATTERIE_CRITIQUE_MS) ? BATTERIE_CRITIQUE : BATTERIE_FAIBLE;
    }
    else {
        _sousSeuilCritique = false;
        etat = (tension < tensionPourPourcentage(POURCENT_BATTERIE_ALERTE)) ? BATTERIE_FAIBLE : BATTERIE_OK;
    }

    _etatBatterie = etat;
    if (etat != precedent) {
        static const char* noms[] = {"OK", "FAIBLE", "CRITIQUE", "ABSENTE"};
        Logger::Log("Etat batterie : " + String(noms[precedent]) + " -> " + noms[etat] +
                    " (" + String(tension, 1) + " V, " + String(PourcentageBatterie(tension)) + " %)");
    }
    return etat;
}

uint8_t Securite::PourcentageBatterie(float tension) {
    float pourcent = (tension - TENSION_BATTERIE_VIDE) / (TENSION_BATTERIE_PLEINE - TENSION_BATTERIE_VIDE) * 100.0f;
    return (uint8_t)constrain(pourcent, 0.0f, 100.0f);
}

float Securite::DistanceAngulaire(float a, float b) {
    float ecart = fmodf(fabsf(a - b), 360.0f);
    return (ecart > 180.0f) ? 360.0f - ecart : ecart; // ex : 359° et 1° -> 2° (et non 358°)
}
bool Securite::VerifierSysteme(MoteurBrushless* const moteurs[], uint8_t nbMoteurs, BilanSecurite& bilan) {
    if (nbMoteurs > SECU_NB_MOTEURS_MAX) {
        nbMoteurs = SECU_NB_MOTEURS_MAX;
    }

    bilan.etatThermique = THERMIQUE_NORMAL;
    bilan.tempMax = -1000.0f;
    bilan.moteurLePlusChaud = 0;
    EtatThermique etatMosfetMax = THERMIQUE_NORMAL;

    // 1. Actualisation et contrôle de santé de chaque moteur
    for (uint8_t i = 0; i < nbMoteurs; i++) {
        MoteurBrushless* moteur = moteurs[i];

        if (!moteur->Actualiser()) {
            // Si le défaut est confirmé, on coupe immédiatement TOUS les moteurs
            if (EstVerrouille()) {
                for (uint8_t j = 0; j < nbMoteurs; j++) {
                    moteurs[j]->ArretSecurite();
                }
            }
            return false;
        }

        // Température moteur
        bilan.etatThermique = max(bilan.etatThermique, moteur->VerifierTemperature());
        if (moteur->GetTempMotor() > bilan.tempMax) {
            bilan.tempMax = moteur->GetTempMotor();
            bilan.moteurLePlusChaud = i;
        }

        // Température MOSFET du variateur VESC
        EtatThermique etatMosfet = VerifierMosfet(i, moteur->GetTempMosfet());
        etatMosfetMax = max(etatMosfetMax, etatMosfet);
        if (etatMosfet == THERMIQUE_CRITIQUE) {
            Declencher(DEFAUT_SURCHAUFFE_MOSFET, i);
        }
    }

    // 2. Surveillance batterie principale (filtrée sur DUREE_BATTERIE_CRITIQUE_MS)
    EtatBatterie etatBatterie = BATTERIE_ABSENTE;
    if (nbMoteurs > 0) {
        etatBatterie = SurveillerBatterie(moteurs[0]->GetVoltage());
        if (etatBatterie == BATTERIE_CRITIQUE) {
            Declencher(DEFAUT_BATTERIE);
        }
    }

    // 3. Surchauffe critique moteur
    if (bilan.etatThermique == THERMIQUE_CRITIQUE) {
        Declencher(DEFAUT_SURCHAUFFE_MOTEUR, bilan.moteurLePlusChaud);
    }

    // 4. Traitement d'une demande de réarmement depuis le site (/reset)
    bool conditionsOk = (bilan.etatThermique != THERMIQUE_CRITIQUE) &&
                        (etatMosfetMax != THERMIQUE_CRITIQUE) &&
                        (etatBatterie != BATTERIE_CRITIQUE);

    if (TraiterDemandeReset(conditionsOk)) {
        for (uint8_t i = 0; i < nbMoteurs; i++) {
            moteurs[i]->ReinitialiserEncodeur(); // Évite un faux saut d'angle si le bras a été bougé à la main
        }
    }

    // 5. Verrou global : maintient les moteurs coupés tant qu'un humain n'a pas réarmé
    if (EstVerrouille()) {
        for (uint8_t i = 0; i < nbMoteurs; i++) {
            moteurs[i]->ArretSecurite();
        }
        return false;
    }

    return true;
}

#pragma endregion
