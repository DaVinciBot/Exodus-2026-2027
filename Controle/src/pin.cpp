#include "pin.h"

// Rester sur ces broches (ADC1) : l'ADC2 ne fonctionne pas avec le Wi-Fi
#pragma region definition des pins des capteurs de pression
const int PIN_PRESSION_BRAS_DROIT_DROIT = 34; // Pin pour le capteur de pression du coude droit
const int PIN_PRESSION_BRAS_DROIT_GAUCHE = 35; // Pin pour le capteur de pression du coude gauche
const int PIN_PRESSION_BRAS_DROIT_HAUT = 32; // Pin pour le capteur de pression de l'épaule droite
const int PIN_PRESSION_BRAS_DROIT_BAS = 33; // Pin pour le capteur de pression de l'épaule gauche
#pragma endregion

#pragma region definition variables drivers VESC
const int RXD2 = 16; // pins pour la communication avec les VESCs
const int TXD2 = 17; // pins pour la communication avec les VESCs
const int PIN_I2C_SDA = 21; // Pin pour la ligne SDA du bus I2C
const int PIN_I2C_SCL = 22; // Pin pour la ligne SCL du bus I2C
#pragma endregion