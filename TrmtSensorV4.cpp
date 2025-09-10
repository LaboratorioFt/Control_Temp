#include "Arduino.h"
#include "TrmtSensorV4.h"

#include <ADS1220_WE.h>
#include <SPI.h>

// Constructor: inicializa los pines y el objeto ads
TrmtSensorV4::TrmtSensorV4(int ChipSelectPin, int DataPin, TermistorType typeTrmt)
{
    _typeTrmt = typeTrmt;
    _ChipSelectPin = ChipSelectPin;
    _DataPin = DataPin;
    ads = new ADS1220_WE(_ChipSelectPin, _DataPin);

    digitalWrite(_ChipSelectPin, HIGH);
    pinMode(_ChipSelectPin, OUTPUT);
}

// Destructor: liberar la memoria asignada a ads
TrmtSensorV4::~TrmtSensorV4() {
    delete ads;
}

void TrmtSensorV4::begin(void)
{
    if (!ads->init()) 
    {
        Serial.println(_ChipSelectPin);
        Serial.println("ADS1220 is not connected!");
        while(1);

        //Serial.print(temp_to_nextion);
        //Serial.print(",");

        //Serial1.print(F("page page3"));
        //Serial1.write(0xff);
        //Serial1.write(0xff);
        //Serial1.write(0xff);
    }
    else
    {
        Serial.println("ADS1220 connected");
    }

    ads->setCompareChannels(ADS1220_MUX_0_3);
    ads->setGain(ADS1220_GAIN_1);
    ads->setDataRate(ADS1220_DR_LVL_0);
    ads->setConversionMode(ADS1220_CONTINUOUS);  
    ads->bypassPGA(true);// true disables PGA, false enables PGA
    ads->setIdacCurrent(ADS1220_IDAC_10_MU_A);
    ads->setIdac1Routing(ADS1220_IDAC_AIN0_REFP1);    
}

float TrmtSensorV4::lecture(void) {
    float A, B, C;
    
    // Seleccionar las constantes según el tipo de termistor
    switch (_typeTrmt) {
        case Old_100K:
            A = _A_Old_100K;
            B = _B_Old_100K;
            C = _C_Old_100K;
            break;
        case New_50K_T0:
            A = _A_New_50K_T0;
            B = _B_New_50K_T0;
            C = _C_New_50K_T0;
            break;
        case New_100K_T:
            A = _A_New_100K_T;
            B = _B_New_100K_T;
            C = _C_New_100K_T;
            break;
        case New_100K_T0:
            A = _A_New_100K_T0;
            B = _B_New_100K_T0;
            C = _C_New_100K_T0;
            break;
        case New_100K_T1:
            A = _A_New_100K_T1;
            B = _B_New_100K_T1;
            C = _C_New_100K_T1;
            break;
        case New_100K_T3:
            A = _A_New_100K_T3;
            B = _B_New_100K_T3;
            C = _C_New_100K_T3;
            break;
        case New_100K_T4:
            A = _A_New_100K_T4;
            B = _B_New_100K_T4;
            C = _C_New_100K_T4;
            break;
        case New_100K_T5:
            A = _A_New_100K_T5;
            B = _B_New_100K_T5;
            C = _C_New_100K_T5;
            break;

        default:
            // Por defecto, usar las constantes del termistor de 100k
            A = _A_New_100K_T;
            B = _B_New_100K_T;
            C = _C_New_100K_T;
            break;
    }
    
    float R = ads->getVoltage_mV() / 10.0;
    //Serial.println("hi");
    R = R*1000;
    float logR = log(R);
    float TEMPERATURA = pow(A + B * logR + C*pow(logR,3),-1) - 273.15;
    
    return TEMPERATURA;
}