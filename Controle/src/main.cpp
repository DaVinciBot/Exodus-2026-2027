// Programme principal, point de départ du projet.
// setup() : exécutée une fois, démarre les moteurs, la sécurité, puis le site (Core 0).
// loop()  : tourne en continu sur le Core 1, contrôle la sécurité puis publie les mesures pour le site.
#include "main.h"
#include "securite.h"
#include "config.h"
#include "moteur.h"

// Moteurs créés dans config.cpp
extern MoteurBrushless MoteurCoudeDroit;
extern MoteurBrushless MoteurCoudeGauche;
extern MoteurBrushless MoteurEpauleDroit;
extern MoteurBrushless MoteurEpauleGauche;




#pragma region Initialisation des instances globales
Web web;
Pression PressionBrasDroitDroit = Pression(PIN_PRESSION_BRAS_DROIT_DROIT);
Pression PressionBrasDroitGauche = Pression(PIN_PRESSION_BRAS_DROIT_GAUCHE);
Pression PressionBrasDroitHaut = Pression(PIN_PRESSION_BRAS_DROIT_HAUT);
Pression PressionBrasDroitBas = Pression(PIN_PRESSION_BRAS_DROIT_BAS);

#pragma endregion




// Liste de tous les moteurs, utilisée pour la sécurité thermique.
// L'ordre doit rester le même que la liste NOMS_MOTEURS dans data/index.html (index envoyé au site).
// Un moteur non branché bloque tout (Actualiser() échoue) : le retirer de la liste tant qu'il n'est pas monté.
MoteurBrushless* const tousLesMoteurs[] = { &MoteurCoudeDroit, &MoteurCoudeGauche, &MoteurEpauleDroit, &MoteurEpauleGauche };


// Mise à jour de la télémétrie pour le serveur Web (Core 0)
void publierTelemetrie(EtatThermique etatThermique, float tempMax, uint8_t moteurLePlusChaud) {
  TelemetrieMoteur telemetry;
  // Mesures du coude droit uniquement
  telemetry.tempMotor = MoteurCoudeDroit.GetTempMotor();
  telemetry.inpVoltage = MoteurCoudeDroit.GetVoltage();
  telemetry.angle = MoteurCoudeDroit.GetPosition();
  telemetry.rpm = MoteurCoudeDroit.GetRpm();
  telemetry.current = MoteurCoudeDroit.GetCurrent();
  telemetry.chargeKg = MoteurCoudeDroit.EstimerChargeKg(0.35f, 0.1f); // levier de 35 cm et kt approx
  // Bilan de tous les moteurs
  telemetry.etatThermique = etatThermique;
  telemetry.tempMax = tempMax;
  telemetry.moteurLePlusChaud = moteurLePlusChaud;
  setTelemetrieMoteur(telemetry);
}

void setup()
{
Serial.begin(115200);
Logger::SetActif(logs_actifs); // Applique l'état initial des logs défini dans config.cpp
Serial2.begin(115200, SERIAL_8N1, RXD2, TXD2);
for (MoteurBrushless* moteur : tousLesMoteurs) {
    moteur->Init();
}

  Securite::Init(); // Verrouille le système si l'ESP32 vient de redémarrer après un plantage / watchdog / chute de tension
  Securite::InitI2C(PIN_I2C_SDA, PIN_I2C_SCL); // Démarre le bus I2C pour les capteurs de pression
  if (TEMP_SIMULEE_MOTEUR >= 0.0f) { // Rappel pour ne pas oublier le mode test activé
    Logger::Log("MODE TEST : température SIMULÉE à " + String(TEMP_SIMULEE_MOTEUR, 1) +
                " °C pour le moteur CAN " + String(CAN_ID_TEMP_SIMULEE) + " ,capteur réel ignoré");
  }
  
  #pragma region lancement du système de fichiers LittleFS
    // En cas d'échec, ni le site ni le watchdog ne démarrent
    if(!LITTLEFS.begin()){
      Logger::Log("Erreur lors de l'initialisation de LittleFS");
      return;
    }
    Logger::Log("LittleFS initialisé avec succès");
  #pragma endregion

  #pragma region lancement du site
  // Execute la tache sur le core 0
  xTaskCreatePinnedToCore(
    Web::tacheServeurWebStatic, // fonction (static wrapper)
    "ServeurWeb",    // nom
    10000,           // taille de la pile (bytes)
    &web,            // paramètres: pointer to the global instance
    1,               // priorité
    NULL,            // task handle (not used)
    0                // core
  );
  Securite::InitWatchdog();
  Logger::Log("Tâche Web lancée sur Core 0.");
  #pragma endregion
}

// Boucle principale (Core 1) : contrôle la sécurité, puis publie les mesures
void loop()
{
  const uint8_t NB_MOTEURS = sizeof(tousLesMoteurs) / sizeof(tousLesMoteurs[0]);

  BilanSecurite bilan;
  // Problème détecté : aucune commande, mais le site reste informé
  if (!Securite::VerifierSysteme(tousLesMoteurs, NB_MOTEURS, bilan)) {
    publierTelemetrie(bilan.etatThermique, bilan.tempMax, bilan.moteurLePlusChaud);
    Securite::NourrirWatchdog();
    delay(20);
    return;
  }

  // Ancien pilotage du coude droit, désactivé
  // bool correctionCD = MoteurCoudeDroit.AngleVerification(false);

  // if(!correctionCD) { //ne s' active que si le moteur n'a pas été corrigé par la fonction AngleVerification() (donc était déjà dans les limites)
  //   if(mode_libre) {
  //     MoteurCoudeDroit.FollowMvt();
  //   } 
  //   else {
  //     if(PressionBrasDroitDroit.capteurDetecte()) {
  //       MoteurCoudeDroit.Turn(true);
  //     } else if(PressionBrasDroitGauche.capteurDetecte()) {
  //       MoteurCoudeDroit.Turn(false);
  //     } else {
  //       MoteurCoudeDroit.Stop();
  //     }
  //   }
  // }

  // Affichage des capteurs de pression (pas encore utilisés pour piloter)
  if (Logger::EstActif()) {
    Logger::Log(String(PressionBrasDroitDroit.capteurDetecte()));
    Logger::Log(String(PressionBrasDroitGauche.capteurDetecte()));
    Logger::Log(String(PressionBrasDroitHaut.capteurDetecte()));
    Logger::Log(String(PressionBrasDroitBas.capteurDetecte()));
  }

  publierTelemetrie(bilan.etatThermique, bilan.tempMax, bilan.moteurLePlusChaud);
  Securite::NourrirWatchdog();
  delay(20);
}