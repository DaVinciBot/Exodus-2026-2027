#include "main.h"
#include "securite.h"

#pragma region Initialisation des instances globales
Web web;
Pression PressionBrasDroitDroit = Pression(PIN_PRESSION_BRAS_DROIT_DROIT);
Pression PressionBrasDroitGauche = Pression(PIN_PRESSION_BRAS_DROIT_GAUCHE);
Pression PressionBrasDroitHaut = Pression(PIN_PRESSION_BRAS_DROIT_HAUT);
Pression PressionBrasDroitBas = Pression(PIN_PRESSION_BRAS_DROIT_BAS);
MoteurBrushless MoteurCoudeDroit = MoteurBrushless(can_id_moteur_coude_droit);
MoteurBrushless MoteurCoudeGauche = MoteurBrushless(can_id_moteur_coude_gauche);
MoteurBrushless MoteurEpauleDroit = MoteurBrushless(can_id_moteur_epaule_droit);
MoteurBrushless MoteurEpauleGauche = MoteurBrushless(can_id_moteur_epaule_gauche);
#pragma endregion

// Liste de tous les moteurs, utilisée pour la sécurité thermique.
// L'ordre doit rester le même que la liste NOMS_MOTEURS dans data/index.html (index envoyé au site).
// Un moteur non branché bloque tout (Actualiser() échoue) : le retirer de la liste tant qu'il n'est pas monté.
MoteurBrushless* const tousLesMoteurs[] = { &MoteurCoudeDroit, &MoteurCoudeGauche, &MoteurEpauleDroit, &MoteurEpauleGauche };

void arreterTousLesMoteurs() {
  for (MoteurBrushless* moteur : tousLesMoteurs) {
    moteur->ArretSecurite();
  }
}

// Mise à jour de la télémétrie pour le serveur Web (Core 0)
void publierTelemetrie(EtatThermique etatThermique, float tempMax, uint8_t moteurLePlusChaud) {
  TelemetrieMoteur telemetry;
  telemetry.tempMotor = MoteurCoudeDroit.GetTempMotor();
  telemetry.inpVoltage = MoteurCoudeDroit.GetVoltage();
  telemetry.angle = MoteurCoudeDroit.GetPosition();
  telemetry.rpm = MoteurCoudeDroit.GetRpm();
  telemetry.current = MoteurCoudeDroit.GetCurrent();
  telemetry.chargeKg = MoteurCoudeDroit.EstimerChargeKg(0.35f, 0.1f); // levier de 35 cm et kt approx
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

  if (TEMP_SIMULEE_MOTEUR >= 0.0f) { // Rappel pour ne pas oublier le mode test activé
    Logger::Log("MODE TEST : température SIMULÉE à " + String(TEMP_SIMULEE_MOTEUR, 1) +
                " °C pour le moteur CAN " + String(CAN_ID_TEMP_SIMULEE) + " ,capteur réel ignoré");
  }
  
  #pragma region lancement du système de fichiers LittleFS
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
  Logger::Log("Tâche Web lancée sur Core 0.");
  #pragma endregion
}

void loop()
{

  // Actualisation + sécurité thermique des 4 moteurs : on garde l'état le plus grave et le moteur le plus chaud
  EtatThermique etatThermique = THERMIQUE_NORMAL;
  float tempMax = -1000.0f;
  uint8_t moteurLePlusChaud = 0;

  for (uint8_t i = 0; i < sizeof(tousLesMoteurs) / sizeof(tousLesMoteurs[0]); i++) {
    MoteurBrushless* moteur = tousLesMoteurs[i];

    if (!moteur->Actualiser()) { // actualise les informations du vesc, stop le moteur et retourne false si il y a un problème
      delay(20);
      return;
    }

    etatThermique = max(etatThermique, moteur->VerifierTemperature());

    if (moteur->GetTempMotor() > tempMax) {
      tempMax = moteur->GetTempMotor();
      moteurLePlusChaud = i;
    }
  }

  // Surchauffe critique : déclenche le verrou d'arrêt d'urgence (module Securite)
  if (etatThermique == THERMIQUE_CRITIQUE) {
    Securite::Declencher(DEFAUT_SURCHAUFFE_MOTEUR, moteurLePlusChaud);
  }

  // Réarmement demandé depuis le site : refusé tant qu'un moteur est encore en état CRITIQUE (pas redescendu sous TEMP_REARMEMENT_MOTEUR)
  Securite::TraiterDemandeReset(etatThermique != THERMIQUE_CRITIQUE);

  // Verrou : moteurs coupés tant qu'un humain n'a pas réarmé. Les VESC continuent d'être lus (températures à jour sur le site)
  if (Securite::EstVerrouille()) {
    arreterTousLesMoteurs();
    publierTelemetrie(etatThermique, tempMax, moteurLePlusChaud);
    delay(20);
    return;
  }

  bool correctionCD = MoteurCoudeDroit.AngleVerification(false);

  if(!correctionCD) { //ne s' active que si le moteur n'a pas été corrigé par la fonction AngleVerification() (donc était déjà dans les limites)
    if(mode_libre) {
      MoteurCoudeDroit.FollowMvt();
    } 
    else {
      if(PressionBrasDroitDroit.capteurDetecte()) {
        MoteurCoudeDroit.Turn(true);
      } else if(PressionBrasDroitGauche.capteurDetecte()) {
        MoteurCoudeDroit.Turn(false);
      } else {
        MoteurCoudeDroit.Stop();
      }
    }
  }

if (Logger::EstActif()) {
    Logger::Log(String(PressionBrasDroitDroit.capteurDetecte()));  
    Logger::Log(String(PressionBrasDroitGauche.capteurDetecte()));  // À changer pour les loadcells
    Logger::Log(String(PressionBrasDroitHaut.capteurDetecte()));  
    Logger::Log(String(PressionBrasDroitBas.capteurDetecte()));
}


  publierTelemetrie(etatThermique, tempMax, moteurLePlusChaud);

  delay(20);

}
