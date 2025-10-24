// ADS1220.cpp - VERSIÓN MODIFICADA CON CALIBRACIÓN DE CORRIENTE IDAC
//
// ⚠️ IMPORTANTE: Esta versión está adaptada específicamente para el módulo
// breakout CJMCU-1220 que tiene resistencias pull-up de 470Ω en los pines
// analógicos conectadas a VCC.
//
// 🔧 DIFERENCIAS con la versión estándar:
//   - Canal 2 usa MUX invertido: AIN3-AIN2 en lugar de AIN2-AIN3
//   - Esto compensa el efecto de las resistencias pull-up internas del módulo
//
// ✨ NUEVAS CARACTERÍSTICAS:
//   - Constructor alternativo con corriente IDAC calibrada real
//   - Método setRealIDACCurrent() para ajustar corriente medida
//   - Función estática calcTemperatureWithCoeffs() para Steinhart-Hart personalizado
//   - Mayor precisión en cálculos de resistencia con corriente calibrada
//
// 📌 CONEXIÓN FÍSICA REQUERIDA:
//   Canal 1: IDAC1 → AIN0 → [NTC1] → AIN1 → GND  (configuración estándar)
//   Canal 2: IDAC2 → AIN2 → GND → [NTC2] → AIN3  (configuración invertida)
//                           ↑
//                      GND conectado aquí, no al final
//
// 📅 Modificado: 23 de octubre de 2025
// 👤 Basado en: ADS1220.cpp original

#include "ADS1220.h"
#include <math.h>

// ==================== CONSTRUCTORES ====================

/**
 * Constructor estándar - usa corriente IDAC nominal
 */
ADS1220::ADS1220(uint8_t cs_pin, uint8_t drdy_pin)
: _cs_pin(cs_pin), _drdy_pin(drdy_pin), _spi(nullptr), _spi_speed(1000000),
  _reg0(0), _reg1(0), _reg2(0), _reg3(0),
  _vref(2.048f), _gain(1), _idac_current_ua(0),
  _idac_current_ua_real(0.0f), _use_real_idac_current(false), _debug(false),
  _shA(0.0), _shB(0.0), _shC(0.0),
  _avg_depth(8), _avg_accum_voltage(0.0f), _avg_count(0),
  _sps_effective(90.0f), _last_conv_micros(0)
{}

/**
 * ✨ NUEVO: Constructor con corriente IDAC calibrada
 * Permite especificar la corriente real medida para mayor precisión
 */
ADS1220::ADS1220(uint8_t cs_pin, uint8_t drdy_pin, float real_idac_current_ua)
: _cs_pin(cs_pin), _drdy_pin(drdy_pin), _spi(nullptr), _spi_speed(1000000),
  _reg0(0), _reg1(0), _reg2(0), _reg3(0),
  _vref(2.048f), _gain(1), _idac_current_ua(0),
  _idac_current_ua_real(real_idac_current_ua), _use_real_idac_current(true), _debug(false),
  _shA(0.0), _shB(0.0), _shC(0.0),
  _avg_depth(8), _avg_accum_voltage(0.0f), _avg_count(0),
  _sps_effective(90.0f), _last_conv_micros(0)
{}

// ==================== MÉTODOS PÚBLICOS ====================

bool ADS1220::begin(SPIClass *spi, uint32_t spi_speed) {
    _spi = spi;
    _spi_speed = spi_speed;
    pinMode(_cs_pin, OUTPUT);
    digitalWrite(_cs_pin, HIGH);
    if (_drdy_pin != 255) pinMode(_drdy_pin, INPUT);
    _spi->begin();
    reset();
    delay(1);
    _updateRegisterCache();
    if (_debug) {
        Serial.println(F("[ADS1220] begin OK"));
        if (_use_real_idac_current) {
            Serial.print(F("[ADS1220] Usando corriente IDAC calibrada: "));
            Serial.print(_idac_current_ua_real, 3);
            Serial.println(F(" µA"));
        }
    }
    return true;
}

void ADS1220::reset() {
    _beginTransaction();
    _sendCommand(ADS1220_CMD_RESET);
    _endTransaction();
    delayMicroseconds(100);
    _reg0=_reg1=_reg2=_reg3=0x00;
    _gain=1; _vref=2.048f;
}

bool ADS1220::isDataReady() {
    if (_drdy_pin == 255) return true;
    return digitalRead(_drdy_pin) == LOW;
}

void ADS1220::startConversion() {
    _beginTransaction();
    _sendCommand(ADS1220_CMD_START_SYNC);
    _endTransaction();
    _last_conv_micros = micros();
}

void ADS1220::powerDown() {
    _beginTransaction();
    _sendCommand(ADS1220_CMD_POWERDOWN);
    _endTransaction();
}

int32_t ADS1220::readADC() {
    _waitForNewDataIfNeeded();
    _beginTransaction();
    _spi->transfer(ADS1220_CMD_RDATA);
    uint8_t b0=_spi->transfer(0x00);
    uint8_t b1=_spi->transfer(0x00);
    uint8_t b2=_spi->transfer(0x00);
    _endTransaction();
    int32_t code=((int32_t)b0<<16)|((int32_t)b1<<8)|b2;
    if (code & 0x00800000) code|=0xFF000000;
    return code;
}

float ADS1220::_codeToVoltage(int32_t code) const {
    float v=(float)code/8388608.0f;
    v*=(_vref/(float)_gain);
    return v;
}

float ADS1220::readVoltage() {
    int32_t code=readADC();
    float v=_codeToVoltage(code);
    if (_avg_depth>1){
        _avg_accum_voltage+=v; _avg_count++;
        if(_avg_count>=_avg_depth){
            float avg=_avg_accum_voltage/(float)_avg_depth;
            _avg_accum_voltage=0; _avg_count=0; return avg;
        }
    }
    return v;
}

// ✨ MODIFICADO: Usa corriente efectiva (real o nominal)
float ADS1220::readResistance() {
    float v=readVoltage();
    float i=_getEffectiveIDACCurrent() / 1e6f;  // Convertir µA a A
    if (i<=0.0f) return NAN;
    return v/i;
}

float ADS1220::_computeTemperatureC(float R) const {
    if (R<=0.0f) return NAN;
    double lnR=log((double)R);
    double invT=_shA + _shB*lnR + _shC*lnR*lnR*lnR;
    return (float)((1.0/invT)-273.15);
}

float ADS1220::readTemperatureC() {
    float R=readResistance();
    if(isnan(R)) return NAN;
    return _computeTemperatureC(R);
}

// ==================== ✨ NUEVAS FUNCIONES DE CORRIENTE IDAC ====================

/**
 * Establece la corriente IDAC real medida
 */
void ADS1220::setRealIDACCurrent(float real_current_ua) {
    _idac_current_ua_real = real_current_ua;
    _use_real_idac_current = true;

    if (_debug) {
        Serial.print(F("[ADS1220] Corriente IDAC real establecida: "));
        Serial.print(_idac_current_ua_real, 3);
        Serial.println(F(" µA"));
    }
}

/**
 * Obtiene la corriente IDAC real en uso
 */
float ADS1220::getRealIDACCurrent() const {
    return _use_real_idac_current ? _idac_current_ua_real : (float)_idac_current_ua;
}

/**
 * Helper interno: devuelve la corriente efectiva a usar en cálculos
 */
float ADS1220::_getEffectiveIDACCurrent() const {
    return _use_real_idac_current ? _idac_current_ua_real : (float)_idac_current_ua;
}

// ==================== ✨ NUEVA FUNCIÓN STEINHART-HART PERSONALIZADA ====================

/**
 * Función estática para calcular temperatura con coeficientes personalizados
 * No depende del estado de la instancia
 */
float ADS1220::calcTemperatureWithCoeffs(float resistance, double A, double B, double C) {
    // Verificar resistencia válida
    if (resistance <= 0.0f || isnan(resistance)) {
        return NAN;
    }

    // Calcular logaritmo natural de la resistencia
    double ln_R = log((double)resistance);

    // Calcular ln(R) al cubo
    double ln_R_cubed = ln_R * ln_R * ln_R;

    // Calcular 1/T en Kelvin usando ecuación Steinhart-Hart
    // 1/T = A + B*ln(R) + C*ln(R)³
    double inv_T_kelvin = A + (B * ln_R) + (C * ln_R_cubed);

    // Convertir a temperatura en Kelvin
    double temp_kelvin = 1.0 / inv_T_kelvin;

    // Convertir a Celsius (T_celsius = T_kelvin - 273.15)
    float temp_celsius = (float)(temp_kelvin - 273.15);

    return temp_celsius;
}

// ==================== CONFIGURACIONES ====================

void ADS1220::configureForThermistor(
    uint16_t idac_current_ua,uint8_t gain,uint8_t data_rate,bool cont,bool rej
){
    _reg0=ADS1220_MUX_AIN0_AVSS;
    switch(gain){
        case 1:_reg0|=ADS1220_GAIN_1;_gain=1;break;
        case 2:_reg0|=ADS1220_GAIN_2;_gain=2;break;
        case 4:_reg0|=ADS1220_GAIN_4;_gain=4;break;
        default:_reg0|=ADS1220_GAIN_1;_gain=1;break;
    }
    _reg0|=ADS1220_PGA_BYPASS_ENABLED;
    _reg1=data_rate|ADS1220_MODE_NORMAL|(cont?ADS1220_CM_CONTINUOUS:ADS1220_CM_SINGLE_SHOT);
    _applySPSFromBits(data_rate);
    _reg2=ADS1220_VREF_INTERNAL|(rej?ADS1220_REJECT_BOTH:ADS1220_REJECT_OFF);
    if(idac_current_ua>=1500)_reg2|=ADS1220_IDAC_1500UA;
    else if(idac_current_ua>=1000)_reg2|=ADS1220_IDAC_1000UA;
    else if(idac_current_ua>=500)_reg2|=ADS1220_IDAC_500UA;
    else if(idac_current_ua>=250)_reg2|=ADS1220_IDAC_250UA;
    else if(idac_current_ua>=100)_reg2|=ADS1220_IDAC_100UA;
    else if(idac_current_ua>=50)_reg2|=ADS1220_IDAC_50UA;
    else if(idac_current_ua>=10)_reg2|=ADS1220_IDAC_10UA;
    else _reg2|=ADS1220_IDAC_OFF;
    _applyIDACuAfromBits(_reg2&0x07);
    _reg3=(ADS1220_IDAC_MUX_AIN0<<5)|(ADS1220_IDAC_MUX_DISABLED<<2);
    writeRegister(ADS1220_REG0,_reg0);
    writeRegister(ADS1220_REG1,_reg1);
    writeRegister(ADS1220_REG2,_reg2);
    writeRegister(ADS1220_REG3,_reg3);
    if(cont) startConversion();
}

void ADS1220::configureForThermistorDifferential(
    uint16_t idac_current_ua,uint8_t gain,uint8_t data_rate,bool cont,bool rej
){
    _reg0=ADS1220_MUX_AIN0_AIN1;
    switch(gain){
        case 1:_reg0|=ADS1220_GAIN_1;_gain=1;break;
        case 2:_reg0|=ADS1220_GAIN_2;_gain=2;break;
        case 4:_reg0|=ADS1220_GAIN_4;_gain=4;break;
        default:_reg0|=ADS1220_GAIN_1;_gain=1;break;
    }
    _reg0|=ADS1220_PGA_BYPASS_ENABLED;
    _reg1=data_rate|ADS1220_MODE_NORMAL|(cont?ADS1220_CM_CONTINUOUS:ADS1220_CM_SINGLE_SHOT);
    _applySPSFromBits(data_rate);
    _reg2=ADS1220_VREF_INTERNAL|(rej?ADS1220_REJECT_BOTH:ADS1220_REJECT_OFF);
    if(idac_current_ua>=1500)_reg2|=ADS1220_IDAC_1500UA;
    else if(idac_current_ua>=1000)_reg2|=ADS1220_IDAC_1000UA;
    else if(idac_current_ua>=500)_reg2|=ADS1220_IDAC_500UA;
    else if(idac_current_ua>=250)_reg2|=ADS1220_IDAC_250UA;
    else if(idac_current_ua>=100)_reg2|=ADS1220_IDAC_100UA;
    else if(idac_current_ua>=50)_reg2|=ADS1220_IDAC_50UA;
    else if(idac_current_ua>=10)_reg2|=ADS1220_IDAC_10UA;
    else _reg2|=ADS1220_IDAC_OFF;
    _applyIDACuAfromBits(_reg2&0x07);
    _reg3=(ADS1220_IDAC_MUX_AIN0<<5)|(ADS1220_IDAC_MUX_AIN1<<2);
    writeRegister(ADS1220_REG0,_reg0);
    writeRegister(ADS1220_REG1,_reg1);
    writeRegister(ADS1220_REG2,_reg2);
    writeRegister(ADS1220_REG3,_reg3);
    if(cont) startConversion();
}

void ADS1220::configureForThermistorDifferentialSingleIDAC(
    uint16_t idac_current_ua,uint8_t gain,uint8_t data_rate,bool cont,bool rej
){
    _reg0=ADS1220_MUX_AIN0_AIN1;
    switch(gain){
        case 1:_reg0|=ADS1220_GAIN_1;_gain=1;break;
        case 2:_reg0|=ADS1220_GAIN_2;_gain=2;break;
        case 4:_reg0|=ADS1220_GAIN_4;_gain=4;break;
        default:_reg0|=ADS1220_GAIN_1;_gain=1;break;
    }
    _reg0|=ADS1220_PGA_BYPASS_ENABLED;
    _reg1=data_rate|ADS1220_MODE_NORMAL|(cont?ADS1220_CM_CONTINUOUS:ADS1220_CM_SINGLE_SHOT);
    _applySPSFromBits(data_rate);
    _reg2=ADS1220_VREF_INTERNAL|(rej?ADS1220_REJECT_BOTH:ADS1220_REJECT_OFF);
    if(idac_current_ua>=1500)_reg2|=ADS1220_IDAC_1500UA;
    else if(idac_current_ua>=1000)_reg2|=ADS1220_IDAC_1000UA;
    else if(idac_current_ua>=500)_reg2|=ADS1220_IDAC_500UA;
    else if(idac_current_ua>=250)_reg2|=ADS1220_IDAC_250UA;
    else if(idac_current_ua>=100)_reg2|=ADS1220_IDAC_100UA;
    else if(idac_current_ua>=50)_reg2|=ADS1220_IDAC_50UA;
    else if(idac_current_ua>=10)_reg2|=ADS1220_IDAC_10UA;
    else _reg2|=ADS1220_IDAC_OFF;
    _applyIDACuAfromBits(_reg2&0x07);
    _reg3=(ADS1220_IDAC_MUX_AIN0<<5)|(ADS1220_IDAC_MUX_DISABLED<<2);
    writeRegister(ADS1220_REG0,_reg0);
    writeRegister(ADS1220_REG1,_reg1);
    writeRegister(ADS1220_REG2,_reg2);
    writeRegister(ADS1220_REG3,_reg3);
    if(cont) startConversion();
}

// ==================== CONFIGURACIÓN DUAL ====================

void ADS1220::configureForDualThermistor(
    uint16_t idac_current_ua, uint8_t gain, uint8_t data_rate, bool rej
){
    // Configurar ganancia
    switch(gain){
        case 1: _gain=1; break;
        case 2: _gain=2; break;
        case 4: _gain=4; break;
        default: _gain=1; break;
    }

    // REG1: data rate, modo normal, single-shot (cambiaremos MUX entre lecturas)
    _reg1 = data_rate | ADS1220_MODE_NORMAL | ADS1220_CM_SINGLE_SHOT;
    _applySPSFromBits(data_rate);

    // REG2: VREF interna, rechazo, IDAC
    _reg2 = ADS1220_VREF_INTERNAL | (rej ? ADS1220_REJECT_BOTH : ADS1220_REJECT_OFF);
    if(idac_current_ua>=1500) _reg2|=ADS1220_IDAC_1500UA;
    else if(idac_current_ua>=1000) _reg2|=ADS1220_IDAC_1000UA;
    else if(idac_current_ua>=500) _reg2|=ADS1220_IDAC_500UA;
    else if(idac_current_ua>=250) _reg2|=ADS1220_IDAC_250UA;
    else if(idac_current_ua>=100) _reg2|=ADS1220_IDAC_100UA;
    else if(idac_current_ua>=50) _reg2|=ADS1220_IDAC_50UA;
    else if(idac_current_ua>=10) _reg2|=ADS1220_IDAC_10UA;
    else _reg2|=ADS1220_IDAC_OFF;
    _applyIDACuAfromBits(_reg2 & 0x07);

    // REG3: IDAC1 -> AIN0, IDAC2 -> AIN2
    _reg3 = (ADS1220_IDAC_MUX_AIN0 << 5) | (ADS1220_IDAC_MUX_AIN2 << 2);

    // Escribir registros (excepto REG0 que se cambiará por canal)
    writeRegister(ADS1220_REG1, _reg1);
    writeRegister(ADS1220_REG2, _reg2);
    writeRegister(ADS1220_REG3, _reg3);

    if (_debug) Serial.println(F("[ADS1220] Dual thermistor configured"));
}

void ADS1220::_configureMuxForChannel(uint8_t channel) {
    uint8_t mux_config;

    if (channel == 1) {
        // Canal 1: AIN0 (positivo) - AIN1 (negativo)
        mux_config = ADS1220_MUX_AIN0_AIN1;
        if (_debug) Serial.println(F("[MUX] Configurando Canal 1: AIN0-AIN1"));
    } else {
        // Canal 2: AIN3 (positivo) - AIN2 (negativo) - MODIFICADO PARA CJMCU-1220
        mux_config = ADS1220_MUX_AIN3_AIN2;
        if (_debug) Serial.println(F("[MUX] Configurando Canal 2: AIN3-AIN2 (INVERTIDO para CJMCU)"));
    }

    // Configurar REG0 con el MUX apropiado
    _reg0 = mux_config;
    switch(_gain){
        case 1: _reg0|=ADS1220_GAIN_1; break;
        case 2: _reg0|=ADS1220_GAIN_2; break;
        case 4: _reg0|=ADS1220_GAIN_4; break;
        default: _reg0|=ADS1220_GAIN_1; break;
    }
    _reg0 |= ADS1220_PGA_BYPASS_ENABLED;

    writeRegister(ADS1220_REG0, _reg0);

    if (_debug) {
        Serial.print(F("[MUX] REG0 escrito = 0x"));
        Serial.print(_reg0, HEX);

        uint8_t verify = readRegister(ADS1220_REG0);
        Serial.print(F(" | Verificación = 0x"));
        Serial.println(verify, HEX);

        uint8_t reg3 = readRegister(ADS1220_REG3);
        Serial.print(F("[MUX] REG3 (IDAC routing) = 0x"));
        Serial.println(reg3, HEX);
    }

    // Tiempo de estabilización crítico después del cambio de MUX
    delay(5);
}

// ✨ MODIFICADO: Usa corriente efectiva en cálculos
DualNTCMeasurement ADS1220::readDualThermistors() {
    DualNTCMeasurement result;

    // ========== Medir NTC1 (AIN0-AIN1) ==========
    if (_debug) Serial.println(F("\n[Dual] Iniciando medición NTC1..."));

    _configureMuxForChannel(1);
    startConversion();
    delay(50);

    result.ntc1_raw_adc = readADC();
    result.ntc1_voltage = _codeToVoltage(result.ntc1_raw_adc);

    float i = _getEffectiveIDACCurrent() / 1e6f;  // ✨ Usa corriente efectiva
    if (i > 0.0f && result.ntc1_voltage > 0.001f) {
        result.ntc1_resistance = result.ntc1_voltage / i;
        result.ntc1_temperature = _computeTemperatureC(result.ntc1_resistance);
        result.ntc1_valid = !isnan(result.ntc1_temperature);
    } else {
        result.ntc1_resistance = NAN;
        result.ntc1_temperature = NAN;
        result.ntc1_valid = false;
    }

    if (_debug) {
        Serial.print(F("[NTC1] V="));
        Serial.print(result.ntc1_voltage, 6);
        Serial.print(F("V R="));
        Serial.print(result.ntc1_resistance, 2);
        Serial.print(F("Ω T="));
        Serial.print(result.ntc1_temperature, 2);
        Serial.print(F("°C RAW="));
        Serial.println(result.ntc1_raw_adc);
    }

    // ========== Medir NTC2 (AIN2-AIN3) ==========
    if (_debug) Serial.println(F("\n[Dual] Iniciando medición NTC2..."));

    _configureMuxForChannel(2);
    startConversion();
    delay(50);

    result.ntc2_raw_adc = readADC();
    result.ntc2_voltage = _codeToVoltage(result.ntc2_raw_adc);

    if (i > 0.0f && result.ntc2_voltage > 0.001f) {
        result.ntc2_resistance = result.ntc2_voltage / i;
        result.ntc2_temperature = _computeTemperatureC(result.ntc2_resistance);
        result.ntc2_valid = !isnan(result.ntc2_temperature);
    } else {
        result.ntc2_resistance = NAN;
        result.ntc2_temperature = NAN;
        result.ntc2_valid = false;
    }

    if (_debug) {
        Serial.print(F("[NTC2] V="));
        Serial.print(result.ntc2_voltage, 6);
        Serial.print(F("V R="));
        Serial.print(result.ntc2_resistance, 2);
        Serial.print(F("Ω T="));
        Serial.print(result.ntc2_temperature, 2);
        Serial.print(F("°C RAW="));
        Serial.println(result.ntc2_raw_adc);
    }

    return result;
}

// ==================== STEINHART-HART ====================

void ADS1220::setSteinhartHartCoeffs(double A,double B,double C){
    _shA=A; _shB=B; _shC=C;
}

void ADS1220::getSteinhartHartCoeffs(double &A,double &B,double &C) const{
    A=_shA; B=_shB; C=_shC;
}

// ==================== MEDIA MÓVIL ====================

void ADS1220::setMovingAverageDepth(uint8_t n){
    if(n==0) n=1;
    if(n>64) n=64;
    _avg_depth=n; _avg_accum_voltage=0.0f; _avg_count=0;
}

uint8_t ADS1220::getMovingAverageDepth() const {
    return _avg_depth;
}

// ==================== SETTERS Y CONFIGURACIÓN ====================

void ADS1220::setMux(uint8_t mux_config){
    _reg0 = (_reg0 & 0x0F) | mux_config;
    writeRegister(ADS1220_REG0,_reg0);
}

void ADS1220::setGainReg(uint8_t gain_bits){
    _reg0 = (_reg0 & 0xF1) | gain_bits;
    writeRegister(ADS1220_REG0,_reg0);
    _applyGainFromBits(gain_bits);
}

void ADS1220::_applyGainFromBits(uint8_t g){
    switch(g){
        case ADS1220_GAIN_1:_gain=1;break;
        case ADS1220_GAIN_2:_gain=2;break;
        case ADS1220_GAIN_4:_gain=4;break;
        default:_gain=1;break;
    }
}

void ADS1220::setDataRate(uint8_t data_rate){
    _reg1 = (_reg1 & 0x1F) | data_rate;
    writeRegister(ADS1220_REG1,_reg1);
    _applySPSFromBits(data_rate);
}

void ADS1220::_applySPSFromBits(uint8_t dr){
    switch(dr){
        case ADS1220_DR_20SPS:_sps_effective=20.0f;break;
        case ADS1220_DR_45SPS:_sps_effective=45.0f;break;
        case ADS1220_DR_90SPS:_sps_effective=90.0f;break;
        case ADS1220_DR_175SPS:_sps_effective=175.0f;break;
        case ADS1220_DR_330SPS:_sps_effective=330.0f;break;
        case ADS1220_DR_600SPS:_sps_effective=600.0f;break;
        case ADS1220_DR_1000SPS:_sps_effective=1000.0f;break;
        default:_sps_effective=90.0f;break;
    }
}

void ADS1220::setOperatingMode(uint8_t mode){
    _reg1 = (_reg1 & 0xE7) | mode;
    writeRegister(ADS1220_REG1,_reg1);
}

void ADS1220::setConversionMode(uint8_t mode){
    _reg1 = (_reg1 & 0xFB) | mode;
    writeRegister(ADS1220_REG1,_reg1);
}

void ADS1220::setVoltageReference(uint8_t vref_sel,float vext){
    _reg2 = (_reg2 & 0x3F) | vref_sel;
    writeRegister(ADS1220_REG2,_reg2);
    if (vref_sel==ADS1220_VREF_INTERNAL) _vref=2.048f;
    else _vref=vext;
}

void ADS1220::setIDACCurrentBits(uint8_t bits){
    _reg2 = (_reg2 & 0xF8) | (bits & 0x07);
    writeRegister(ADS1220_REG2,_reg2);
    _applyIDACuAfromBits(bits & 0x07);
}

void ADS1220::_applyIDACuAfromBits(uint8_t bits){
    switch(bits){
        case ADS1220_IDAC_OFF:_idac_current_ua=0;break;
        case ADS1220_IDAC_10UA:_idac_current_ua=10;break;
        case ADS1220_IDAC_50UA:_idac_current_ua=50;break;
        case ADS1220_IDAC_100UA:_idac_current_ua=100;break;
        case ADS1220_IDAC_250UA:_idac_current_ua=250;break;
        case ADS1220_IDAC_500UA:_idac_current_ua=500;break;
        case ADS1220_IDAC_1000UA:_idac_current_ua=1000;break;
        case ADS1220_IDAC_1500UA:_idac_current_ua=1500;break;
    }
}

void ADS1220::setIDACRouting(uint8_t idac1_mux,uint8_t idac2_mux){
    _reg3 = ((idac1_mux & 0x07) << 5) | ((idac2_mux & 0x07) << 2);
    writeRegister(ADS1220_REG3,_reg3);
}

// ==================== UTILIDADES ====================

float ADS1220::getVoltageReference() const {
    return _vref;
}

uint8_t ADS1220::getCurrentGain() const {
    return _gain;
}

uint16_t ADS1220::getIDACuA() const {
    return _idac_current_ua;
}

void ADS1220::setDebug(bool en){
    _debug=en;
}

// ==================== REGISTROS ====================

uint8_t ADS1220::readRegister(uint8_t reg){
    uint8_t value;
    _beginTransaction();
    _spi->transfer(ADS1220_CMD_RREG | (reg<<2));
    value=_spi->transfer(0x00);
    _endTransaction();
    return value;
}

void ADS1220::writeRegister(uint8_t reg,uint8_t value){
    _beginTransaction();
    _spi->transfer(ADS1220_CMD_WREG | (reg<<2));
    _spi->transfer(value);
    _endTransaction();
    delayMicroseconds(10);
}

void ADS1220::readAllRegisters(uint8_t *data){
    _beginTransaction();
    _spi->transfer(ADS1220_CMD_RREG | (0<<2) | 0x03);
    for(int i=0;i<4;i++) data[i]=_spi->transfer(0x00);
    _endTransaction();
}

// ==================== DIAGNÓSTICO ====================

// ✨ MODIFICADO: Usa corriente efectiva
bool ADS1220::willSaturateAt(float R_ohm) const{
    float i=_getEffectiveIDACCurrent() / 1e6f;
    if (i<=0.0f) return false;
    float v=i*R_ohm;
    return v >= getFullScaleVoltage()*0.98f;
}

float ADS1220::getFullScaleVoltage() const{
    return _vref/(float)_gain;
}

// ==================== TRANSACCIONES SPI ====================

void ADS1220::_beginTransaction(){
    _spi->beginTransaction(SPISettings(_spi_speed, MSBFIRST, SPI_MODE1));
    digitalWrite(_cs_pin, LOW);
    delayMicroseconds(1);
}

void ADS1220::_endTransaction(){
    delayMicroseconds(1);
    digitalWrite(_cs_pin, HIGH);
    _spi->endTransaction();
}

void ADS1220::_sendCommand(uint8_t command){
    _spi->transfer(command);
}

void ADS1220::_updateRegisterCache(){
    uint8_t regs[4];
    readAllRegisters(regs);
    _reg0=regs[0]; _reg1=regs[1]; _reg2=regs[2]; _reg3=regs[3];
}

void ADS1220::_waitForNewDataIfNeeded(){
    if (_drdy_pin != 255){
        uint32_t t0=micros();
        while(!isDataReady()){
            if ((micros()-t0)>1000000UL) break;
        }
    } else {
        if (_sps_effective<=0.0f) _sps_effective=90.0f;
        uint32_t period_us=(uint32_t)(1000000.0f/_sps_effective)+50;
        uint32_t now=micros();
        uint32_t elapsed=now-_last_conv_micros;
        if (elapsed<period_us) delayMicroseconds(period_us - elapsed);
        _last_conv_micros=micros();
    }
}

// ==================== RAW HELPERS ====================

int32_t ADS1220::readRaw(){
    return readADC();
}

float ADS1220::rawCodeToVoltage(int32_t code){
    return _codeToVoltage(code);
}

// ✨ MODIFICADO: Usa corriente efectiva
float ADS1220::rawCodeToResistance(int32_t code){
    float v=_codeToVoltage(code);
    float i=_getEffectiveIDACCurrent() / 1e6f;
    if (i<=0.0f) return NAN;
    return v/i;
}
