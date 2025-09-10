#include <TrmtSensorV4.h>

#define CSP1 7 // Pin CS para el módulo 1
#define DP1 6  // Pin DRDY para el módulo 1
#define CSP2 8 // Pin CS para el módulo 2
#define DP2 9  // Pin DRDY para el módulo 2

// Crear objetos para los termistores
TrmtSensorV4 sensor1(CSP1, DP1, New_100K_T); // Termistor 100k viejo
TrmtSensorV4 sensor2(CSP2, DP2, New_100K_T0);  // Termistor 50k nuevo

void setup() {
  Serial.begin(9600);
  sensor1.begin();
  sensor2.begin();
}

void loop() {
  float temp1 = sensor1.lecture();
  float temp2 = sensor2.lecture();

  Serial.print("Temperatura 1: ");
  Serial.print(temp1);
  Serial.print(" °C, Temperatura 2: ");
  Serial.print(temp2);
  Serial.println(" °C");

  delay(1000);
}