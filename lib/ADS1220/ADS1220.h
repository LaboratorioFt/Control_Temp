// ADS1220.h - VERSIÓN MODIFICADA CON CALIBRACIÓN DE CORRIENTE IDAC
//
// NUEVAS CARACTERÍSTICAS:
// ✅ Constructor alternativo con corriente IDAC calibrada real
// ✅ Método setRealIDACCurrent() para ajustar corriente medida
// ✅ Función calcTemperatureWithCoeffs() para Steinhart-Hart con coeficientes personalizados
// ✅ Soporte dual de termistores con corrientes individuales
//
// Modificado: 23 de octubre de 2025

#ifndef ADS1220_H
#define ADS1220_H

#include <Arduino.h>
#include <SPI.h>

/**
 * @file ADS1220.h
 * @brief Librería C++ para TI ADS1220 orientada a Arduino/ESP32.
 *
 * Características:
 *  - Lectura de termistor 100k vía IDAC (corriente constante en AIN0 o AIN0-AIN1).
 *  - Modo single-ended o diferencial con PGA bypass.
 *  - Conversión Steinhart–Hart completa (A,B,C).
 *  - Media móvil configurable.
 *  - Rechazo 50/60 Hz, SPS ajustable, modo continuo o single-shot.
 *  - Chequeo de saturación/headroom.
 *  - API alta (readTemperatureC) y baja (raw, voltaje, resistencia).
 *  - Soporte para medición dual de termistores NTC (canales independientes).
 *  - ✨ NUEVO: Calibración de corriente IDAC real para mayor precisión.
 *  - ✨ NUEVO: Cálculo de temperatura con coeficientes Steinhart-Hart personalizados.
 */

// ---------------------- Comandos ADS1220 ----------------------
#define ADS1220_CMD_RESET       0x06
#define ADS1220_CMD_START_SYNC  0x08
#define ADS1220_CMD_POWERDOWN   0x02
#define ADS1220_CMD_RDATA       0x10
#define ADS1220_CMD_RREG        0x20
#define ADS1220_CMD_WREG        0x40

// ---------------------- Registros -----------------------------
#define ADS1220_REG0            0x00
#define ADS1220_REG1            0x01
#define ADS1220_REG2            0x02
#define ADS1220_REG3            0x03

// ---- REG0: MUX[7:4], GAIN[3:1], PGA_BYPASS[0]
#define ADS1220_MUX_AIN0_AIN1   0x00
#define ADS1220_MUX_AIN0_AVSS   0x80
#define ADS1220_MUX_AIN1_AVSS   0x90
#define ADS1220_MUX_AIN2_AIN3   0x10
#define ADS1220_MUX_AIN3_AIN2   0x20
#define ADS1220_GAIN_1          0x00
#define ADS1220_GAIN_2          0x02
#define ADS1220_GAIN_4          0x04
#define ADS1220_GAIN_8          0x06
#define ADS1220_GAIN_16         0x08
#define ADS1220_GAIN_32         0x0A
#define ADS1220_GAIN_64         0x0C
#define ADS1220_GAIN_128        0x0E
#define ADS1220_PGA_BYPASS_ENABLED  0x01
#define ADS1220_PGA_BYPASS_DISABLED 0x00

// ---- REG1: DR[7:5], MODE[4:3], CM[2]
#define ADS1220_DR_20SPS        0x00
#define ADS1220_DR_45SPS        0x20
#define ADS1220_DR_90SPS        0x40
#define ADS1220_DR_175SPS       0x60
#define ADS1220_DR_330SPS       0x80
#define ADS1220_DR_600SPS       0xA0
#define ADS1220_DR_1000SPS      0xC0
#define ADS1220_MODE_NORMAL     0x00
#define ADS1220_MODE_DUTY_CYCLE 0x08
#define ADS1220_MODE_TURBO      0x10
#define ADS1220_CM_SINGLE_SHOT  0x00
#define ADS1220_CM_CONTINUOUS   0x04

// ---- REG2: VREF[7:6], REJ[5:4], IDAC[2:0]
#define ADS1220_VREF_INTERNAL    0x00
#define ADS1220_VREF_REFP0_REFN0 0x40
#define ADS1220_VREF_REFP1_REFN1 0x80
#define ADS1220_VREF_AVDD        0xC0
#define ADS1220_REJECT_OFF       0x00
#define ADS1220_REJECT_BOTH      0x10
#define ADS1220_REJECT_50HZ      0x20
#define ADS1220_REJECT_60HZ      0x30
#define ADS1220_IDAC_OFF         0x00
#define ADS1220_IDAC_10UA        0x01
#define ADS1220_IDAC_50UA        0x02
#define ADS1220_IDAC_100UA       0x03
#define ADS1220_IDAC_250UA       0x04
#define ADS1220_IDAC_500UA       0x05
#define ADS1220_IDAC_1000UA      0x06
#define ADS1220_IDAC_1500UA      0x07

// ---- REG3: IDAC1[7:5], IDAC2[4:2], DRDY[1]
#define ADS1220_IDAC_MUX_DISABLED 0x00
#define ADS1220_IDAC_MUX_AIN0     0x01
#define ADS1220_IDAC_MUX_AIN1     0x02
#define ADS1220_IDAC_MUX_AIN2     0x03
#define ADS1220_IDAC_MUX_AIN3     0x04
#define ADS1220_IDAC_MUX_REFP0    0x05
#define ADS1220_IDAC_MUX_REFN0    0x06
#define ADS1220_DRDY_MODE         0x02

// ---- Estructura para mediciones duales
struct DualNTCMeasurement {
    float ntc1_voltage;
    float ntc1_resistance;
    float ntc1_temperature;
    int32_t ntc1_raw_adc;

    float ntc2_voltage;
    float ntc2_resistance;
    float ntc2_temperature;
    int32_t ntc2_raw_adc;

    bool ntc1_valid;
    bool ntc2_valid;
};

// ===================== Clase principal ===========================
class ADS1220 {
public:
    // ---- Constructores ----
    /**
     * Constructor estándar - usa corriente IDAC nominal del chip
     * @param cs_pin Pin de Chip Select
     * @param drdy_pin Pin de Data Ready (255 si no se usa)
     */
    ADS1220(uint8_t cs_pin, uint8_t drdy_pin = 255);

    /**
     * ✨ NUEVO: Constructor con corriente IDAC calibrada
     * Permite especificar la corriente real medida para mayor precisión
     * @param cs_pin Pin de Chip Select
     * @param drdy_pin Pin de Data Ready (255 si no se usa)
     * @param real_idac_current_ua Corriente IDAC real medida en microamperes
     */
    ADS1220(uint8_t cs_pin, uint8_t drdy_pin, float real_idac_current_ua);

    bool begin(SPIClass *spi = &SPI, uint32_t spi_speed = 1000000);

    // ---- Control básico ----
    void reset();
    void startConversion();
    void powerDown();
    bool isDataReady();

    // ---- Lecturas simples (canal único) ----
    int32_t readADC();
    float   readVoltage();
    float   readResistance();
    float   readTemperatureC();

    // ---- Configuración principal (canal único) ----
    void configureForThermistor(
        uint16_t idac_current_ua = 10,
        uint8_t  gain = 1,
        uint8_t  data_rate = ADS1220_DR_90SPS,
        bool     continuous_mode = true,
        bool     reject_mains_both = true
    );

    void configureForThermistorDifferential(
        uint16_t idac_current_ua = 10,
        uint8_t  gain = 1,
        uint8_t  data_rate = ADS1220_DR_90SPS,
        bool     continuous_mode = true,
        bool     reject_mains_both = true
    );

    void configureForThermistorDifferentialSingleIDAC(
        uint16_t idac_current_ua = 10,
        uint8_t  gain = 1,
        uint8_t  data_rate = ADS1220_DR_90SPS,
        bool     continuous_mode = true,
        bool     reject_mains_both = true
    );

    // ---- Configuración y lectura dual ----
    void configureForDualThermistor(
        uint16_t idac_current_ua = 10,
        uint8_t  gain = 1,
        uint8_t  data_rate = ADS1220_DR_90SPS,
        bool     reject_mains_both = true
    );

    DualNTCMeasurement readDualThermistors();

    // ---- ✨ NUEVO: Gestión de corriente IDAC real ----
    /**
     * Establece la corriente IDAC real medida para cálculos precisos
     * Útil cuando la corriente real difiere del valor nominal
     * @param real_current_ua Corriente medida en microamperes (ej: 9.87, 10.15, etc.)
     */
    void setRealIDACCurrent(float real_current_ua);

    /**
     * Obtiene la corriente IDAC real que se está usando en los cálculos
     * @return Corriente en microamperes
     */
    float getRealIDACCurrent() const;

    // ---- ✨ NUEVO: Cálculo de temperatura con coeficientes personalizados ----
    /**
     * Calcula temperatura usando coeficientes Steinhart-Hart personalizados
     * Útil para termistores con coeficientes diferentes
     *
     * Ecuación: 1/T = A + B*ln(R) + C*ln(R)³
     *
     * @param resistance Resistencia del termistor en Ohms
     * @param A Coeficiente A de Steinhart-Hart
     * @param B Coeficiente B de Steinhart-Hart
     * @param C Coeficiente C de Steinhart-Hart
     * @return Temperatura en grados Celsius, o NAN si hay error
     */
    static float calcTemperatureWithCoeffs(float resistance, double A, double B, double C);

    // ---- Steinhart–Hart (coeficientes por defecto de la instancia) ----
    void setSteinhartHartCoeffs(double A, double B, double C);
    void getSteinhartHartCoeffs(double &A, double &B, double &C) const;

    // ---- Media móvil ----
    void setMovingAverageDepth(uint8_t n);
    uint8_t getMovingAverageDepth() const;

    // ---- Lecturas raw ----
    int32_t readRaw();
    float   rawCodeToVoltage(int32_t code);
    float   rawCodeToResistance(int32_t code);

    // ---- Setters varios ----
    void setMux(uint8_t mux_config);
    void setGainReg(uint8_t gain_bits);
    void setDataRate(uint8_t data_rate);
    void setOperatingMode(uint8_t mode);
    void setConversionMode(uint8_t mode);
    void setVoltageReference(uint8_t vref_sel, float vref_volts_if_external = 2.048f);
    void setIDACCurrentBits(uint8_t bits);
    void setIDACRouting(uint8_t idac1_mux, uint8_t idac2_mux);

    // ---- Utilidades ----
    float    getVoltageReference() const;
    uint8_t  getCurrentGain() const;
    uint16_t getIDACuA() const;
    void     setDebug(bool en);

    // ---- Registros ----
    uint8_t readRegister(uint8_t reg);
    void    writeRegister(uint8_t reg, uint8_t value);
    void    readAllRegisters(uint8_t *data);

    // ---- Diagnóstico ----
    bool  willSaturateAt(float resistance_ohm) const;
    float getFullScaleVoltage() const;

private:
    uint8_t   _cs_pin;
    uint8_t   _drdy_pin;
    SPIClass *_spi;
    uint32_t  _spi_speed;

    uint8_t _reg0, _reg1, _reg2, _reg3;

    float   _vref;
    uint8_t _gain;
    uint16_t _idac_current_ua;          // Corriente nominal configurada
    float    _idac_current_ua_real;     // ✨ NUEVO: Corriente real medida
    bool     _use_real_idac_current;    // ✨ NUEVO: Flag para usar corriente real
    bool     _debug;

    // Steinhart–Hart coeficientes
    double _shA, _shB, _shC;

    // Media móvil
    uint8_t  _avg_depth;
    float    _avg_accum_voltage;
    uint8_t  _avg_count;

    float    _sps_effective;
    uint32_t _last_conv_micros;

    // Internos
    void _beginTransaction();
    void _endTransaction();
    void _sendCommand(uint8_t command);
    void _updateRegisterCache();
    void _applyIDACuAfromBits(uint8_t bits);
    void _applyGainFromBits(uint8_t bits);
    void _applySPSFromBits(uint8_t dr_bits);
    void _waitForNewDataIfNeeded();
    float _codeToVoltage(int32_t code) const;
    float _computeTemperatureC(float resistance) const;
    float _getEffectiveIDACCurrent() const;  // ✨ NUEVO: Helper interno

    // Helper para medición dual
    void _configureMuxForChannel(uint8_t channel);
};

#endif // ADS1220_H
