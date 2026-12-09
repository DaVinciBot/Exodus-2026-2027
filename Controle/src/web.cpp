//Définition de la classe Web pour le serveur web en mode AP

#include "web.h"
#include "securite.h"

static TelemetrieMoteur g_telemetrie = {0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0.0f, 0, 0.0f, 0};
static portMUX_TYPE g_telemetrieMux = portMUX_INITIALIZER_UNLOCKED;

void setTelemetrieMoteur(const TelemetrieMoteur& data) {
    portENTER_CRITICAL(&g_telemetrieMux);
    g_telemetrie = data;
    portEXIT_CRITICAL(&g_telemetrieMux);
}

TelemetrieMoteur getTelemetrieMoteur() {
    TelemetrieMoteur copie;
    portENTER_CRITICAL(&g_telemetrieMux);
    copie = g_telemetrie;
    portEXIT_CRITICAL(&g_telemetrieMux);
    return copie;
}

#pragma region Tâche du Serveur Web en mode Point Accès (AP) | sur core 0

Web::Web() : server(80) {}

void Web::tacheServeurWebStatic(void* parameter)
{
  Web* instance = static_cast<Web *>(parameter);
  if (instance)
  {
    instance->tacheServeurWeb();
  }
  vTaskDelete(NULL);
}

void Web::tacheServeurWeb() // tâche du serveur web (instance)
{
  // Setup() de la tâche
  WiFi.softAP(this->_ssid, this->_password);
  Logger::Log("Nom du réseau: " + String(this->_ssid));
  Logger::Log("Mot de passe du réseau: " + String(this->_password));
  Logger::Log("Adresse IP de l'AP: " + WiFi.softAPIP().toString());

  server.on("/", [this]() {
    File file = LITTLEFS.open("/index.html", "r");
    if (!file) {
      this->server.send(500, "text/plain", "Erreur: Fichier index.html absent");
      return;
    }
    this->server.streamFile(file, "text/html");
    file.close();
  });

  server.on("/dvbFavicon.png", [this]() {
    File file = LITTLEFS.open("/dvbFavicon.png", "r");
    if (!file) {
      this->server.send(500, "image/png", "Erreur: Fichier dvbFavicon.png absent");
      return;
    }
    this->server.streamFile(file, "image/png");
    file.close();
  });

  // Endpoint API pour fournir les données des moteurs et de la charge en temps réel
  server.on("/data", [this]() {
    TelemetrieMoteur t = getTelemetrieMoteur();

    // État du verrou lu directement dans le module Securite (protégé pour les deux cœurs)
    CodeDefaut defaut = Securite::GetDefaut();
    int batteriePct = (t.inpVoltage < TENSION_MIN_BATTERIE_PRESENTE) ? -1 : Securite::PourcentageBatterie(t.inpVoltage); // -1 = pas de batterie (USB)

    char jsonResponse[512];
    snprintf(jsonResponse, sizeof(jsonResponse),
      "{\"tempMotor\":%.1f,\"battery\":%.1f,\"angle\":%.1f,\"rpm\":%.0f,\"current\":%.2f,\"chargeKg\":%.2f,"
      "\"etatThermique\":%u,\"tempAlerte\":%.0f,\"tempCritique\":%.0f,\"tempRearmement\":%.0f,"
      "\"tempMax\":%.1f,\"moteurLePlusChaud\":%u,"
      "\"verrouille\":%s,\"defaut\":%u,\"nomDefaut\":\"%s\",\"moteurEnDefaut\":%d,\"batteriePct\":%d}",
      t.tempMotor, t.inpVoltage, t.angle, t.rpm, t.current, t.chargeKg,
      (unsigned)t.etatThermique, TEMP_ALERTE_MOTEUR, TEMP_CRITIQUE_MOTEUR, TEMP_REARMEMENT_MOTEUR,
      t.tempMax, (unsigned)t.moteurLePlusChaud,
      Securite::EstVerrouille() ? "true" : "false", (unsigned)defaut, Securite::NomDefaut(defaut),
      (int)Securite::GetMoteurEnDefaut(), batteriePct
    );
    this->server.send(200, "application/json", jsonResponse);
  });

  // Arrêt d'urgence depuis le site : verrouille immédiatement le système (les moteurs sont coupés au prochain tour de loop())
  server.on("/estop", HTTP_POST, [this]() {
    Securite::Declencher(DEFAUT_ARRET_WEB);
    this->server.send(200, "text/plain", "Arret d'urgence active");
  });

  // Demande de réarmement : traitée par loop(), qui la refuse si les conditions de sécurité ne sont pas réunies
  server.on("/reset", HTTP_POST, [this]() {
    Securite::DemanderReset();
    this->server.send(202, "text/plain", "Demande de rearmement envoyee");
  });

  server.begin();
  Logger::Log("Site Internet démarré");

  // Loop() de la tâche
  for (;;)
  {
    server.handleClient();

    delay(2); // permet d'éviter le watchdog timer reset | en gros de faire crash l'ESP32
  }
}

#pragma endregion