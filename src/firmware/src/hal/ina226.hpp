#pragma once

#include <Arduino.h>
#include <Wire.h>
#include <stdint.h>

struct INA226Reading {
    float busVoltageV;
    float shuntVoltageMv;
    float currentA;
    float powerW;
};

// Driver INA226 sem dependência externa. O valor do shunt real do módulo
// e a corrente máxima esperada são obrigatórios para calibrar corrente/potência.
// Wire deve ter sido inicializado uma única vez pelo chamador.
class INA226 {
public:
    bool begin(TwoWire& bus,
               float shuntResistanceOhms,
               float maxExpectedCurrentA,
               uint8_t address = 0x40);

    bool read(INA226Reading& reading);
    bool isInitialized() const;
    float currentLsbA() const;
    // Quantas vezes o chip reiniciou sozinho e foi reconfigurado.
    uint32_t resetCount() const { return _resetCount; }

private:
    bool writeRegister(uint8_t reg, uint16_t value);
    bool readRegister(uint8_t reg, uint16_t& value);

    TwoWire* _bus = nullptr;
    uint8_t _address = 0x40;
    bool _initialized = false;
    uint16_t _calibration = 0;
    uint32_t _resetCount = 0;
    float _currentLsbA = 0.0f;
    float _shuntResistanceOhms = 0.0f;
};
