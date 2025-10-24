#ifndef TrmtSensorV4_h
#define TrmtSensorV4_h

#include <Arduino.h>
#include <ADS1220_WE.h>
#include <SPI.h>

// Enumerador para los tipos de termistores soportados
enum TermistorType {
  Old_100K,  // Termistor de 100k (viejo)
  New_50K_T0,   // Termistor de 50k (nuevo)
  New_100K_T0,
  New_100K_T1,
  New_100K_T3,
  New_100K_T4,
  New_100K_T5,
  New_100K_T   // Termistor de 100k (nuevo)
};

class TrmtSensorV4 {
  public:
    TrmtSensorV4(int ChipSelectPin, int DataPin, TermistorType type);  // Cambio a TermistorType
    ~TrmtSensorV4();
    float lecture(void);
    void begin(void);
  private:
    TermistorType _typeTrmt;  // Cambio a TermistorType
    int _ChipSelectPin;
    int _DataPin;
    ADS1220_WE* ads;
    // Constantes de Steinhart-Hart para cada termistor
    const float _A_Old_100K = 0.00159965939062;
    const float _B_Old_100K = 0.000100565063525;
    const float _C_Old_100K = 4.0485600803e-07;
    
    const float _A_New_50K_T0 = 1.077268e-03;
    const float _B_New_50K_T0 = 1.956624e-04;
    const float _C_New_50K_T0 = 1.397811e-07;
    
    const float _A_New_100K_T = 0.5895341655e-03;
    const float _B_New_100K_T = 2.281278911e-04;
    const float _C_New_100K_T = 0.6272475692e-07;

    const float _A_New_100K_T0 = 0.1559750459e-03; //2.89104762e-05;ajuste python    //0.9541495971e-03; original
    const float _B_New_100K_T0 = 2.750229258e-04;  //-1.40027292e-05; ajuste python  //1.850451089e-04; original
    const float _C_New_100K_T0 = 0.1696565726e-07; //7.79884948e-07; ajuste python   //1.765758271e-07; original

    const float _A_New_100K_T1 = -0.1827054518e-03;
    const float _B_New_100K_T1 = 3.240205028e-04;
    const float _C_New_100K_T1 = -1.262144738e-07;
 
    const float _A_New_100K_T3 = 2.71573316e-05;
    const float _B_New_100K_T3 = -1.30151447e-05;
    const float _C_New_100K_T3 = 7.33937115e-07;

    const float _A_New_100K_T4 = 0.6887624973e-03;
    const float _B_New_100K_T4 = 2.143338353e-04;
    const float _C_New_100K_T4 = 1.225199240e-07;

    const float _A_New_100K_T5 = 0.8762196480e-03;
    const float _B_New_100K_T5 = 1.875274528e-04;
    const float _C_New_100K_T5 = 2.021079501e-07;

};

#endif
