#include <temp_driver.h>

///////PINES DEL DRIVER//////
#define RPWM 3//salida pwm
#define LPWM 2//salida pwm
#define SWICHT_ON_OFF 4 //salida digital Enable\Disable drivers
/////////CONTRUCTOR DEL DIVER_1/////
temp_driver riseup(RPWM,LPWM);
int bite = 0;

void setup() 
{
//Inicializa los modos de los pines de los drivers
  pinMode(SWICHT_ON_OFF,OUTPUT);//PIN para habilitar DRIVER
  digitalWrite(SWICHT_ON_OFF,1);//Se inicializa DRIVER en OFF
  Serial.begin(9600);
}

void loop() {
  while( Serial.available()>0 )
  {
    bite = Serial.parseInt();
    Serial.println(bite);
    riseup.rise_L(bite);
  }

}
