#include <Arduino.h>
#include <ArduinoJson.h>
#include "communication/RemoteCommand.h"
#include "navigation/SessionRecorder.h"
#include <atomic>
#include <utility>
#include <Wire.h>
#include <math.h>
#include <nvs_flash.h>
#include <esp_random.h>
#include <stdio.h>
#include <string.h>
#include <freertos/FreeRTOS.h>
#include <freertos/task.h>

#include "config/board_pins.hpp"
#include "config/mechanical_config.hpp"
#include "config/sensor_calibration.hpp"
#include "config/sonar_sampling.hpp"
#include "config/run_config.hpp"
#include "control/start_delay.hpp"
#include "control/front_approach_policy.hpp"
#include "control/guided_lateral_clearance.hpp"
#include "config/maze_config.hpp"
#include "config/network_config.hpp"
#include "communication/TelemetryClient.h"
#include "hal/encoder_n20.hpp"
#include "hal/imu_mpu6500.hpp"
#include "hal/ina226.hpp"
#include "hal/motor_drv8833.hpp"
#include "hal/ultrasonic_us100.hpp"
#include "control/motion_controller.hpp"
#include "control/odometry.hpp"
#include "control/pid_controller.hpp"
#include "navigation/MazeMap.h"
#include "navigation/MazeSolver.h"

namespace {

constexpr uint32_t CONTROL_PERIOD_US = 5000UL;
constexpr uint32_t MAX_LATERAL_SAMPLE_AGE_MS = SonarSampling::MAX_SAMPLE_AGE_MS;
std::atomic<bool> samplingEnabled{true};
std::atomic<bool> samplingPaused{false};

MotorDRV8833 motors;
EncoderN20 encoderLeft;
EncoderN20 encoderRight;
IMUMPU6500 imu;
INA226 powerMonitor;
UltrasonicUS100 sensorFront;
UltrasonicUS100 sensorLeft;
UltrasonicUS100 sensorRight;
mm::TelemetryClient telemetryClient;

mm::SessionBuffer routeBuffer;
mm::SessionRecorder routeRecorder(routeBuffer);
bool telemetryClientReady = false;
bool remoteMissionActive = false;
bool remoteWasConnected = false;
const char* remoteState = "ready";
char lastStopReason[128]{};
uint32_t peakSensorAgeMs=0;
uint32_t remoteBootId = 0, lastRobotStatusMs = 0;
char previousStartId[33]{};
char remoteInput[256]{};
size_t remoteInputLength = 0;
bool droppingRemoteInput = false;

bool terminalTelemetryPublished = false;
uint32_t telemetrySessionId = 0;
uint32_t telemetrySessionStartedMs = 0;
uint32_t lastTelemetryPublishMs = 0;
uint32_t lastPowerSampleMs = 0;
bool powerMonitorReady = false;
bool powerReadingValid = false;
INA226Reading latestPowerReading{};

Odometry odometry;
PIDController leftPid(1.5f, 5.0f, 0.0f, -80.0f, 100.0f);
PIDController rightPid(1.5f, 5.0f, 0.0f, -80.0f, 100.0f);
MotionController motion(motors, encoderLeft, encoderRight, imu, odometry,
                        leftPid, rightPid);

// O sampler de hardware é a única camada que dispara os ultrassons. O estimador
// e o alinhamento PID consomem o mesmo snapshot, sem leituras duplicadas.
using LateralSnapshot = SonarSnapshot;

portMUX_TYPE lateralMux = portMUX_INITIALIZER_UNLOCKED;
LateralSnapshot lateralSnapshot;

LateralSnapshot getLateralSnapshot() {
    LateralSnapshot copy;
    portENTER_CRITICAL(&lateralMux);
    copy = lateralSnapshot;
    portEXIT_CRITICAL(&lateralMux);
    return copy;
}

MazeConfig mazeConfig{};
mm::MazeMap mazeMap;

StartDelay startDelay;
uint16_t frontEchoRecoveries=0;
bool ready = false;
bool hardwareReady = false;
bool attemptUsed = false;
// Depois de um arco o lado de dentro termina junto da ponta da parede interna (invisível
// aos sonares, que ficam na frente): a reta seguinte começa inclinada para longe dela.
float postAvoidYawDeg=0.0f;
constexpr float POST_AVOID_DEG=8.0f;
constexpr float POST_AVOID_MM=40.0f;
GuidedLateralClearance guidedLateralClearance;
MotionControllerConfig motionConfig;
struct PivotDiagnostic {
    float targetDeg = 0.0f;
    float peakAxleShiftMm = 0.0f;
    uint32_t startedMs = 0;
    uint32_t lastSampleMs = 0;

    bool active() const { return targetDeg != 0.0f; }
} pivotDiagnostic;
// Teste de curva em arco aberto (comandos 'a'/'A'). Geometria simulada:
// com eixo a 86 mm da frente e 125 mm de largura, arco de 100 mm iniciado
// com o eixo 110 mm antes do centro da célula passa com ~11 mm de folga.
namespace ArcTest {
constexpr float RADIUS_MM = 100.0f;
// Leitura do sonar frontal no início do arco: (85 + 110) mm - eixo→sensor (~85 mm).
constexpr float FRONT_TRIGGER_CM = 11.0f;
// A 11 cm o sensor lateral fica na quina da abertura e a leitura oscila (labirinto, 23/11):
// a abertura é conferida antes, com a frente a 8 cm, e só então o robô recua até 11 cm.
constexpr float SIDE_CHECK_FRONT_CM = 8.0f;
constexpr float FRONT_TOLERANCE_CM = 0.6f; // ajuste fino do motor passa 4–10 mm do alvo
// Lado da curva precisa estar livre. O sensor lateral fica ~40 mm à frente do eixo,
// perto da ponta da parede; o feixe largo pode pegar a quina, então o limite é baixo.
constexpr float SIDE_OPEN_MIN_CM = 8.0f;
constexpr uint8_t MAX_CORRECTIONS = 3;
constexpr uint32_t SETTLE_MS = 400;
constexpr uint32_t LOG_PERIOD_MS = 50;
// Contato no arco (roda travada): recua e completa o ângulo que falta.
constexpr uint8_t MAX_RECOVERIES = 5;
constexpr float RECOVERY_RETREAT_MM = 15.0f;
}
// Início adaptativo do arco: o raio real nas missões ficou ~70 mm (não 100), e começando com
// a frente a 11 cm o robô terminava ~40 mm para dentro do corredor novo, encostado na quina.
// O arco começa com a frente em (raio real + 10 mm), aprendido a cada arco sem contato.
// Raio real dos arcos nas corridas boas: 95-104 mm (início com a frente a ~10,5 cm).
float arcLearnedRadiusMm = 95.0f;
float arcTriggerCm() {
    return fminf(11.0f, fmaxf(7.0f, (arcLearnedRadiusMm + 10.0f) / 10.0f));
}

struct ArcDiagnostic {
    enum class Phase : uint8_t { None, Delay, Measure, Approach, Settle, Arc, Recover, Exit };
    Phase phase = Phase::None;
    int dir = 0;              // +1 esquerda, -1 direita
    uint8_t corrections = 0;
    uint8_t recoveries = 0;   // recuos depois de contato durante o arco
    bool sideConfirmed = false; // abertura conferida perto da parede (frente ~8 cm)
    float doneDeg = 0.0f;     // ângulo já girado em trechos anteriores do arco
    uint32_t startedMs = 0;
    uint32_t phaseMs = 0;
    uint32_t lastLogMs = 0;
    bool active() const { return phase != Phase::None; }
} arcDiagnostic;
uint32_t attemptStartedMs = 0;
uint32_t lastControlUpdateUs = 0;

void publishSensorSnapshot(const UltrasonicReading& front,
                           const UltrasonicReading& left,
                           const UltrasonicReading& right,
                           uint32_t sampleStartedAtMs) {
    static SonarMedian3 filters[3];
    const auto f=filters[0].push(front,sampleStartedAtMs);
    const auto l=filters[1].push(left,sampleStartedAtMs);
    const auto r=filters[2].push(right,sampleStartedAtMs);
    portENTER_CRITICAL(&lateralMux);
    lateralSnapshot.hasFilters=true;
    lateralSnapshot.filteredFront=f;lateralSnapshot.filteredLeft=l;lateralSnapshot.filteredRight=r;
    lateralSnapshot.front = front;
    lateralSnapshot.left = left;
    lateralSnapshot.right = right;
    lateralSnapshot.sampledAtMs = sampleStartedAtMs;
    lateralSnapshot.ready = true;
    portEXIT_CRITICAL(&lateralMux);
}

void waitSonarQuietInterval() {
    const uint32_t started = millis();
    while (static_cast<uint32_t>(millis() - started) < SonarSampling::QUIET_INTERVAL_MS)
        vTaskDelay(1);
}

// Executa no núcleo de sensores; pulseIn() nunca bloqueia o ciclo PID principal.
void lateralSensorTask(void*) {
    for (;;) {
        if (!samplingEnabled.load()) {
            digitalWrite(BoardPins::ULTRASONIC_FRONT.trigger, LOW);
            digitalWrite(BoardPins::ULTRASONIC_LEFT.trigger, LOW);
            digitalWrite(BoardPins::ULTRASONIC_RIGHT.trigger, LOW);
            samplingPaused.store(true);
            vTaskDelay(pdMS_TO_TICKS(10));
            continue;
        }
        samplingPaused.store(false);
        const uint32_t sampleStartedAtMs = millis();
        const UltrasonicReading front = sensorFront.measure();
        waitSonarQuietInterval();
        const UltrasonicReading left = sensorLeft.measure();
        waitSonarQuietInterval();
        const UltrasonicReading right = sensorRight.measure();
        publishSensorSnapshot(front, left, right, sampleStartedAtMs);
        waitSonarQuietInterval();
    }
}

float initialHeadingRadians(Direction heading) {
    constexpr float kHalfPiRadians = 1.57079632679489661923f;
    constexpr float kPiRadians = 3.14159265358979323846f;
    switch (heading) {
        case Direction::East: return 0.0f;
        case Direction::North: return kHalfPiRadians;
        case Direction::West: return kPiRadians;
        case Direction::South: return -kHalfPiRadians;
    }
    return 0.0f;
}

void finishRoute(mm::EndReason reason) {
    if (routeRecorder.running() && routeRecorder.end(millis(),reason))
        telemetryClient.publishSessionEnd(routeBuffer);
}

// Missão autônoma (navigation/MissionRunner.hpp, incluído antes do loop()).
bool nmActive();
void nmReset();
void safeStop(const char *reason, mm::EndReason endReason = mm::EndReason::Error) {
    nmReset();
    snprintf(lastStopReason,sizeof(lastStopReason),"%s",reason);
    terminalTelemetryPublished = false;
    remoteMissionActive = false;
    remoteState = endReason == mm::EndReason::ManualStop ? "stopped" : "error";
    ready = false;
    startDelay.cancel();
    pivotDiagnostic = {};
    arcDiagnostic = {};
    postAvoidYawDeg = 0.0f;
    motion.stop();
    motors.brake();
    motors.setEnabled(false);
    finishRoute(endReason);
    Serial.printf("Tentativa interrompida: %s\n", reason);
}

uint16_t medianMm(uint16_t* values, uint8_t count) {
    for (uint8_t a = 0; a < count; ++a)
        for (uint8_t b = a + 1; b < count; ++b)
            if (values[b] < values[a]) { const uint16_t v = values[a]; values[a] = values[b]; values[b] = v; }
    return values[count / 2];
}

uint32_t generateTelemetrySessionId() {
    uint32_t id = static_cast<uint32_t>(esp_random() ^ micros() ^ millis());
    if (id == 0) id = 1;
    return id;
}

const char* mazeFormatName() {
    if (mazeConfig.cols == 4 && mazeConfig.rows == 4) return "4x4";
    if (mazeConfig.cols == 8 && mazeConfig.rows == 4) return "8x4";
    if (mazeConfig.cols == 12 && mazeConfig.rows == 4) return "12x4";
    return "desconhecido";
}

const char* telemetryRobotState() {
    if(nmActive())return "NAVIGATING";
    if(motion.isSensorPaused())return "STOPPED";
    if(!strcmp(remoteState,"error"))return "ERROR";
    if(!strcmp(remoteState,"completed"))return "FINISHED";
    return "STOPPED";
}

void formatNullableFloat(bool valid, float value, char* output, size_t capacity,
                         unsigned decimals = 2) {
    if (!valid || !isfinite(value)) {
        snprintf(output, capacity, "null");
        return;
    }
    snprintf(output, capacity, decimals == 3 ? "%.3f" : "%.2f", value);
}

bool beginPowerMonitor() {
    // Percorrer os endereços anteriores (como uma varredura do I2C) destrava o barramento:
    // sem isso o INA226 não responde na partida (NACK, código 2), testado em 24/11.
    for (uint8_t address = 0x08; address < BoardPins::INA226_ADDRESS; ++address) {
        Wire.beginTransmission(address);
        Wire.endTransmission();
    }
    Wire.beginTransmission(BoardPins::INA226_ADDRESS);
    const uint8_t probe = Wire.endTransmission();
    const bool ok = probe == 0 && powerMonitor.begin(Wire, mm::network::INA226_SHUNT_RESISTANCE_OHMS,
                              mm::network::INA226_MAX_EXPECTED_CURRENT_A, BoardPins::INA226_ADDRESS);
    return ok;
}

// Só no cabo (bateria desligada) o INA226 lê perto de 0 V: não é bateria fraca.
enum class BatteryState : uint8_t { NoSensor, Off, On };
constexpr float BATTERY_OFF_BELOW_V = 3.0f;
BatteryState batteryState() {
    if (!powerMonitorReady || !powerReadingValid) return BatteryState::NoSensor;
    return latestPowerReading.busVoltageV < BATTERY_OFF_BELOW_V ? BatteryState::Off : BatteryState::On;
}
const char* batteryStateName(BatteryState state) {
    return state == BatteryState::On ? "ligada" : state == BatteryState::Off ? "desligada" : "sem_sensor";
}
bool batteryOn() { return batteryState() == BatteryState::On; }

void printBattery() {
    const BatteryState state = batteryState();
    if (state == BatteryState::On)
        Serial.printf("BATERIA: ligada %.2f V, %.0f mA\n", latestPowerReading.busVoltageV,
                      latestPowerReading.currentA * 1000.0f);
    else if (state == BatteryState::Off)
        Serial.printf("BATERIA: desligada (%.2f V; carrinho so no cabo)\n", latestPowerReading.busVoltageV);
    else
        Serial.println("BATERIA: sem leitura (sensor INA226 nao responde)");
}

// O INA226 do robô trava ~1 s depois de configurado (não responde mais no I2C; ruído na
// alimentação, testado em 30/11) e volta depois de uma varredura do barramento. Por isso a
// bateria é lida só com o carrinho parado, destravando o sensor quando preciso. Durante a
// corrida o I2C fica só para o giroscópio e vale a última leitura de antes da largada.
void samplePowerMonitor(uint32_t nowMs, bool force = false) {
    if (ready) return;
    if (!force && static_cast<uint32_t>(nowMs - lastPowerSampleMs) <
                      mm::network::POWER_SAMPLE_PERIOD_MS) {
        return;
    }

    lastPowerSampleMs = nowMs;
    INA226Reading reading{};
    const auto readOk = [&reading]() {
        return powerMonitor.read(reading) && isfinite(reading.busVoltageV) && isfinite(reading.currentA);
    };
    powerReadingValid = powerMonitorReady && readOk();
    if (!powerReadingValid) {
        powerMonitorReady = beginPowerMonitor();
        powerReadingValid = powerMonitorReady && readOk();
    }
    if (powerReadingValid) latestPowerReading = reading;
    // Avisa pelo cabo quando a bateria é ligada ou desligada.
    static BatteryState lastState = BatteryState::NoSensor;
    static bool announced = false;
    const BatteryState state = batteryState();
    if (!announced || state != lastState) { announced = true; lastState = state; printBattery(); }
}

void publishTelemetryIfDue(uint32_t nowMs) {
    if (!telemetryClientReady || telemetrySessionId == 0) return;
    // Tentativa encerrada (chegada, erro ou parada): publica a última amostra e para.
    const bool terminalState = !ready && !startDelay.pending() &&
        (!strcmp(remoteState,"completed") || !strcmp(remoteState,"error") || !strcmp(remoteState,"stopped"));
    if (terminalState && terminalTelemetryPublished) return;
    if (lastTelemetryPublishMs != 0 &&
        static_cast<uint32_t>(nowMs - lastTelemetryPublishMs) <
            mm::network::TELEMETRY_PERIOD_MS) {
        return;
    }
    lastTelemetryPublishMs = nowMs;
    if (terminalState && !telemetryClient.connected()) return;

    const LateralSnapshot snapshot = getLateralSnapshot();
    const uint32_t sensorAge = snapshot.ready
        ? static_cast<uint32_t>(nowMs - snapshot.sampledAtMs)
        : UINT32_MAX;
    const bool snapshotFresh = snapshot.ready && sensorAge <= MAX_LATERAL_SAMPLE_AGE_MS;

    const auto filteredFront=snapshot.frontEstimate(nowMs);
    const auto filteredLeft=snapshot.leftEstimate(nowMs);
    const auto filteredRight=snapshot.rightEstimate(nowMs);
    char batteryVoltage[20];
    char batteryCurrent[20];
    char frontDistance[20];
    char leftDistance[20];
    char rightDistance[20];
    formatNullableFloat(batteryOn(), latestPowerReading.busVoltageV,
                        batteryVoltage, sizeof(batteryVoltage), 2);
    formatNullableFloat(batteryOn(), latestPowerReading.currentA,
                        batteryCurrent, sizeof(batteryCurrent), 3);
    formatNullableFloat(snapshotFresh && filteredFront.valid,
                        filteredFront.distanceCm * 10.0f,
                        frontDistance, sizeof(frontDistance), 2);
    formatNullableFloat(snapshotFresh && filteredLeft.valid,
                        filteredLeft.distanceCm * 10.0f,
                        leftDistance, sizeof(leftDistance), 2);
    formatNullableFloat(snapshotFresh && filteredRight.valid,
                        filteredRight.distanceCm * 10.0f,
                        rightDistance, sizeof(rightDistance), 2);

    const Pose2D pose = motion.getPose();
    float headingDegrees = pose.headingRad * 180.0f / 3.14159265358979323846f;
    while (headingDegrees > 180.0f) headingDegrees -= 360.0f;
    while (headingDegrees < -180.0f) headingDegrees += 360.0f;
    if (!isfinite(headingDegrees)) headingDegrees = 0.0f;

    // Os controladores operam em mm/s; o dashboard apresenta velocidades em m/s.
    const bool motionActive = motion.getStatus() == MotionStatus::Running;
    const float leftSpeedMps = motionActive ? motion.getLeftSpeedMmS() / 1000.0f : 0.0f;
    const float rightSpeedMps = motionActive ? motion.getRightSpeedMmS() / 1000.0f : 0.0f;
    const float pidErrorMps = motionActive ? motion.getPidErrorMmS() / 1000.0f : 0.0f;

    char payload[440];
    const int length = snprintf(
        payload, sizeof(payload),
        "{\"type\":\"telemetry\",\"session_id\":%lu,"
        "\"t_ms\":%lu,\"battery_voltage\":%s,"
        "\"battery_current_a\":%s,\"pid_error\":%.5f,"
        "\"wheels_speed\":{\"left\":%.5f,\"right\":%.5f},"
        "\"heading_deg\":%.2f,\"robot_state\":\"%s\","
        "\"sensor_distances_mm\":{\"front\":%s,"
        "\"left\":%s,\"right\":%s}}",
        static_cast<unsigned long>(telemetrySessionId),
        static_cast<unsigned long>(static_cast<uint32_t>(nowMs - telemetrySessionStartedMs)),
        batteryVoltage, batteryCurrent,
        isfinite(pidErrorMps) ? pidErrorMps : 0.0f,
        isfinite(leftSpeedMps) ? leftSpeedMps : 0.0f,
        isfinite(rightSpeedMps) ? rightSpeedMps : 0.0f,
        headingDegrees, telemetryRobotState(),
        frontDistance, leftDistance, rightDistance);

    if (length <= 0 || static_cast<size_t>(length) >= sizeof(payload)) {
        Serial.println("HU-10: falha ao serializar a telemetria; amostra descartada.");
        return;
    }
    if (!telemetryClient.publishTelemetry(payload, static_cast<size_t>(length))) {
        Serial.printf("HU-10: fila de telemetria indisponível/cheia (descartes=%lu).\n",
                      static_cast<unsigned long>(telemetryClient.droppedMessages()));
    } else if (terminalState) {
        terminalTelemetryPublished = true;
    }
}

bool initializeTelemetry() {
    if (MM_BT_DEVICE_NAME[0] == '\0') {
        Serial.println("HU-10: configure MM_BT_DEVICE_NAME em network_config.local.hpp.");
        return false;
    }

    if (!telemetryClient.begin()) {
        Serial.println("HU-10: não foi possível iniciar o cliente de telemetria.");
        return false;
    }

    telemetrySessionId = generateTelemetrySessionId();
    telemetrySessionStartedMs = millis();
    char sessionStart[160];
    const int length = snprintf(
        sessionStart, sizeof(sessionStart),
        "{\"type\":\"session_start\",\"device_session_id\":%lu,"
        "\"tipo_labirinto\":\"%s\",\"tentativa\":1}",
        static_cast<unsigned long>(telemetrySessionId), mazeFormatName());
    if (length <= 0 || static_cast<size_t>(length) >= sizeof(sessionStart) ||
        !telemetryClient.publishSessionStart(sessionStart, static_cast<size_t>(length))) {
        telemetrySessionId = 0;
        Serial.println("HU-10: falha ao preparar o início da sessão; telemetria desativada.");
        return false;
    }

    terminalTelemetryPublished = false;
    lastTelemetryPublishMs = 0;
    telemetryClientReady = true;
    mm::SessionPose startPose;
    startPose.row = mazeConfig.start.row;
    startPose.col = mazeConfig.start.col;
    startPose.heading = static_cast<uint8_t>(mazeConfig.initialHeading);
    routeRecorder.begin(telemetrySessionId, startPose, telemetrySessionStartedMs, mazeFormatName(), 1);
    char configPacket[80];
    const int configLength=snprintf(configPacket,sizeof(configPacket),
        "{\"type\":\"maze\",\"width\":%u,\"height\":%u}",mazeConfig.cols,mazeConfig.rows);
    telemetryClient.publishMazeConfig(configPacket,configLength,mazeConfig.cols,mazeConfig.rows);
    Serial.printf("HU-10: cliente Bluetooth iniciado; sessão do dispositivo=%lu; envio nominal a cada %lu ms.\n",
                  static_cast<unsigned long>(telemetrySessionId),
                  static_cast<unsigned long>(mm::network::TELEMETRY_PERIOD_MS));
    return true;
}

MotionControllerConfig guidedMotionConfig() {
    auto config = motionConfig;
    config.maxLinearSpeedMmS = 60.0f;
    config.linearAccelerationMmS2 = 120.0f;
    config.forwardTimeoutMs = 8500; // Um trecho inteiro pode avançar a 35 mm/s.
    config.maxAngularSpeedDegS = 35.0f;
    config.turnKpDegPerSecPerDeg = 2.0f;
    return config;
}

bool prepareAttempt(bool fromWebsite = false) {
    if (!samplingEnabled.load() || !hardwareReady || ready || startDelay.pending() || pivotDiagnostic.active() ||
        (attemptUsed && !fromWebsite)) {
        Serial.println("INICIO RECUSADO: inicializacao falhou ou tentativa ja utilizada; reinicie.");
        return false;
    }
    if (!telemetryClient.resetMissionCache()) {
        Serial.println("INICIO RECUSADO: aguardando envio da tentativa anterior.");
        return false;
    }
    motors.setEnabled(false);
    Serial.println("Calibrando IMU antes da partida; manter robo imovel.");
    if (!imu.calibrateGyroZ(1000,3) || !encoderLeft.resetCount() || !encoderRight.resetCount()) {
        safeStop("calibracao/encoders na partida"); hardwareReady = false; return false;
    }
    const Pose2D initialPose = {0, 0, initialHeadingRadians(mazeConfig.initialHeading)};
    // Mapa vazio a cada tentativa: o labirinto muda entre as tentativas.
    if (!motion.begin(guidedMotionConfig(), initialPose) || !mazeMap.init(mazeConfig.cols, mazeConfig.rows)) {
        safeStop("inicializacao da tentativa"); hardwareReady = false; return false;
    }
    attemptUsed = true;
    attemptStartedMs = millis();
    if (!initializeTelemetry()) {
        safeStop("inicializacao da telemetria"); return false;
    }
    remoteMissionActive = fromWebsite;
    lastStopReason[0]=0;peakSensorAgeMs=0;frontEchoRecoveries=0;
    remoteState = "armed";
    ready = false;
    startDelay.arm(millis(), RunConfig::START_DELAY_MS);
    Serial.println("MISSAO ARMADA: partida em5s; motores OFF durante espera; x cancela.");
    return true;
}

void armPivotDiagnostic(float targetDeg) {
    if (!hardwareReady || !samplingEnabled.load() || ready || startDelay.pending() || pivotDiagnostic.active()) {
        Serial.println("GIRO TESTE RECUSADO: robo ocupado, sensores pausados ou hardware indisponivel.");
        return;
    }
    motors.setEnabled(false);
    Serial.println("GIRO TESTE: calibrando IMU; mantenha o robo imovel e em piso livre.");
    if (!imu.calibrateGyroZ()) {
        safeStop("falha na calibracao da IMU para o giro");
        return;
    }
    pivotDiagnostic = {};
    pivotDiagnostic.targetDeg = targetDeg;
    startDelay.arm(millis(), RunConfig::START_DELAY_MS);
    Serial.printf("GIRO TESTE ARMADO: %.0f graus para %s em 5s; x cancela.\n",
                  fabsf(targetDeg), targetDeg > 0.0f ? "esquerda" : "direita");
}

void updatePivotDiagnostic() {
    const bool starting = startDelay.consumeIfDue(millis());
    if (!starting && startDelay.pending()) return;

    const auto frame = getLateralSnapshot();
    const uint32_t nowMs = millis();
    if (!frame.ready || nowMs - frame.sampledAtMs > MAX_LATERAL_SAMPLE_AGE_MS) {
        safeStop("giro teste: quadro dos sensores desatualizado");
        return;
    }
    // Em piso aberto pode não haver eco. Um eco curto continua protegendo a manobra.
    const auto tooNear = [](const UltrasonicReading& reading) {
        return reading.tooClose || (reading.valid && reading.distanceCm <= 5.0f);
    };
    const bool blocked = tooNear(frame.front) || tooNear(frame.left) || tooNear(frame.right);
    if (starting) {
        if (blocked) { safeStop("giro teste: coloque o robo longe das paredes"); return; }
        imu.resetYaw();
        if (!motion.begin(guidedMotionConfig(), {0.0f, 0.0f, 0.0f})) {
            safeStop("giro teste: falha ao iniciar encoders ou IMU");
            return;
        }
        motors.setEnabled(true);
        if (!motion.startGuidedPivot(pivotDiagnostic.targetDeg)) {
            safeStop("giro teste: falha ao iniciar movimento");
            return;
        }
        const float arcMm = fabsf(pivotDiagnostic.targetDeg) * MechanicalSettings::kPi / 180.0f *
            motionConfig.wheelTrackMm * 0.5f;
        Serial.printf("GIRO TESTE: arco nominal %.1fmm por roda; bitola=%.1fmm; ticks/mm E=%.3f D=%.3f\n",
                      arcMm, motionConfig.wheelTrackMm, motionConfig.leftCountsPerMm, motionConfig.rightCountsPerMm);
        pivotDiagnostic.startedMs = pivotDiagnostic.lastSampleMs = millis();
        lastControlUpdateUs = micros();
        return;
    }

    if (blocked) motion.brakeForObstacle();
    const uint32_t nowUs = micros();
    const uint32_t elapsedUs = nowUs - lastControlUpdateUs;
    if (elapsedUs < CONTROL_PERIOD_US) return;
    lastControlUpdateUs = nowUs;
    motion.update(static_cast<float>(elapsedUs) / 1000000.0f);
    const auto pose = motion.getPose();
    const float shiftMm = hypotf(pose.xMm, pose.yMm);
    pivotDiagnostic.peakAxleShiftMm = fmaxf(pivotDiagnostic.peakAxleShiftMm, shiftMm);

    const auto status = motion.getStatus();
    const bool done = status != MotionStatus::Running;
    if (!done && nowMs - pivotDiagnostic.lastSampleMs < 250) return;
    pivotDiagnostic.lastSampleMs = nowMs;
    const auto travel = motion.getWheelTravel();
    const float encoderDeg = (travel.rightMm - travel.leftMm) / motionConfig.wheelTrackMm *
        180.0f / MechanicalSettings::kPi;
    Serial.printf("GIRO %s ms=%lu IMU=%+.2fgraus encoder=%+.2fgraus E=%+.2fmm(%ld ticks) D=%+.2fmm(%ld ticks) eixo=(%+.2f,%+.2f)mm\n",
                  done ? "FINAL" : "AMOSTRA", static_cast<unsigned long>(nowMs - pivotDiagnostic.startedMs),
                  motion.getTurnAngleDeg(), encoderDeg, travel.leftMm, static_cast<long>(travel.leftTicks),
                  travel.rightMm, static_cast<long>(travel.rightTicks), pose.xMm, pose.yMm);
    if (done) {
        Serial.printf("GIRO RESULTADO status=%u motivo=%u alvo=%+.0fgraus deriva_final=%.2fmm pico=%.2fmm\n",
                      static_cast<unsigned>(status), static_cast<unsigned>(motion.getFailureReason()),
                      pivotDiagnostic.targetDeg, shiftMm, pivotDiagnostic.peakAxleShiftMm);
        pivotDiagnostic = {};
    }
}

// Mediana de 5 disparos de um sonar, com a amostragem de fundo pausada (motores parados).
bool measureIsolatedCm(UltrasonicUS100& sensor, float& cm) {
    float values[5]{};
    int count = 0, tooClose = 0;
    for (int i = 0; i < 5; ++i) {
        delay(30);
        const auto reading = sensor.measure();
        if (reading.valid) values[count++] = reading.distanceCm;
        else if (reading.tooClose) ++tooClose;
    }
    // Colado na parede o sonar fica abaixo do alcance mínimo: é parede, não "sem leitura".
    if (count < 3 && tooClose >= 3) { cm = 1.5f; return true; }
    if (count < 3) { cm = NAN; return false; }
    for (int a = 0; a < count; ++a)
        for (int b = a + 1; b < count; ++b)
            if (values[b] < values[a]) { const float v = values[a]; values[a] = values[b]; values[b] = v; }
    cm = values[count / 2];
    return true;
}

bool measureAllIsolated(float& front, float& left, float& right) {
    samplingEnabled.store(false);
    const uint32_t requestedAt = millis();
    while (!samplingPaused.load() && millis() - requestedAt < 200) delay(1);
    if (!samplingPaused.load()) { samplingEnabled.store(true); return false; }
    measureIsolatedCm(sensorFront, front);
    measureIsolatedCm(sensorLeft, left);
    measureIsolatedCm(sensorRight, right);
    samplingEnabled.store(true);
    return true;
}

const char* arcPhaseName(ArcDiagnostic::Phase phase) {
    switch (phase) {
        case ArcDiagnostic::Phase::Delay: return "ESPERA";
        case ArcDiagnostic::Phase::Measure: return "MEDIR";
        case ArcDiagnostic::Phase::Approach: return "APROXIMAR";
        case ArcDiagnostic::Phase::Settle: return "ASSENTAR";
        case ArcDiagnostic::Phase::Arc: return "ARCO";
        case ArcDiagnostic::Phase::Recover: return "RECUO";
        case ArcDiagnostic::Phase::Exit: return "SAIDA";
        default: return "-";
    }
}

// Linha de debug completa: fase, sonares filtrados, encoders, velocidades, IMU e pose.
void logArcDebug(uint32_t nowMs, bool force = false) {
    if (!force && nowMs - arcDiagnostic.lastLogMs < ArcTest::LOG_PERIOD_MS) return;
    arcDiagnostic.lastLogMs = nowMs;
    const auto frame = getLateralSnapshot();
    const auto f = frame.frontEstimate(nowMs), l = frame.leftEstimate(nowMs), r = frame.rightEstimate(nowMs);
    const auto travel = motion.getWheelTravel();
    const auto pose = motion.getPose();
    Serial.printf("DBG t=%lu fase=%s F=%.1f L=%.1f R=%.1f encE=%.1f encD=%.1f "
                  "velE=%.0f/%.0f velD=%.0f/%.0f ang=%.2f x=%.1f y=%.1f arcoErro=%.1f st=%u mot=%u\n",
                  static_cast<unsigned long>(nowMs - arcDiagnostic.startedMs), arcPhaseName(arcDiagnostic.phase),
                  f.valid ? f.distanceCm : -1.0f, l.valid ? l.distanceCm : -1.0f, r.valid ? r.distanceCm : -1.0f,
                  travel.leftMm, travel.rightMm,
                  motion.getLeftSpeedMmS(), motion.getLeftTargetMmS(),
                  motion.getRightSpeedMmS(), motion.getRightTargetMmS(),
                  motion.getTurnAngleDeg(), pose.xMm, pose.yMm,
                  arcDiagnostic.phase == ArcDiagnostic::Phase::Arc ? motion.getArcPathErrorMm() : 0.0f,
                  static_cast<unsigned>(motion.getStatus()), static_cast<unsigned>(motion.getFailureReason()));
}

void armArcDiagnostic(int dir) {
    if (!hardwareReady || !samplingEnabled.load() || ready || startDelay.pending() ||
        pivotDiagnostic.active() || arcDiagnostic.active()) {
        Serial.println("ARCO TESTE RECUSADO: robo ocupado, sensores pausados ou hardware indisponivel.");
        return;
    }
    motors.setEnabled(false);
    Serial.println("ARCO TESTE: calibrando IMU; mantenha o robo imovel, alinhado no corredor e de frente para a parede.");
    if (!imu.calibrateGyroZ()) { safeStop("falha na calibracao da IMU para o arco"); return; }
    arcDiagnostic = {};
    arcDiagnostic.dir = dir;
    arcDiagnostic.phase = ArcDiagnostic::Phase::Delay;
    arcDiagnostic.startedMs = millis();
    startDelay.arm(millis(), RunConfig::START_DELAY_MS);
    Serial.printf("ARCO TESTE ARMADO: curva a %s, raio %.0fmm, inicio com frente=%.1fcm; partida em 5s; x cancela.\n",
                  dir > 0 ? "esquerda" : "direita", ArcTest::RADIUS_MM, arcTriggerCm());
}

void finishArcDiagnostic(const char* outcome) {
    motion.stop();
    motors.brake();
    motors.setEnabled(false);
    delay(300);
    float f = NAN, l = NAN, r = NAN;
    measureAllIsolated(f, l, r);
    const auto pose = motion.getPose();
    const float lastSegmentDeg = motion.getTurnAngleDeg() * static_cast<float>(arcDiagnostic.dir);
    Serial.printf("ARCO RESULTADO %s: angulo_total=%.2fgraus recuos=%u eixo=(%+.1f,%+.1f)mm limite=%u aviso_trajeto=%u\n",
                  outcome, arcDiagnostic.doneDeg + lastSegmentDeg, static_cast<unsigned>(arcDiagnostic.recoveries),
                  pose.xMm, pose.yMm,
                  static_cast<unsigned>(motion.arcHardLimit()), static_cast<unsigned>(motion.arcPathWarning()));
    Serial.printf("ARCO SENSORES FINAIS (parado) F=%.2f L=%.2f R=%.2f cm\n", f, l, r);
    arcDiagnostic = {};
}

void updateArcDiagnostic() {
    using Phase = ArcDiagnostic::Phase;
    const uint32_t nowMs = millis();
    const float turnSide = static_cast<float>(arcDiagnostic.dir);

    if (arcDiagnostic.phase == Phase::Delay) {
        if (!startDelay.consumeIfDue(nowMs)) return;
        imu.resetYaw();
        if (!motion.begin(guidedMotionConfig(), {0.0f, 0.0f, 0.0f})) {
            safeStop("arco teste: falha ao iniciar encoders ou IMU");
            return;
        }
        arcDiagnostic.phase = Phase::Measure;
        arcDiagnostic.phaseMs = nowMs;
    }

    if (arcDiagnostic.phase == Phase::Measure) {
        float f = NAN, l = NAN, r = NAN;
        if (!measureAllIsolated(f, l, r)) { safeStop("arco teste: sonares nao pausaram"); return; }
        Serial.printf("ARCO MEDIDA (parado) F=%.2f L=%.2f R=%.2f cm; alvo F=%.1f\n", f, l, r, arcTriggerCm());
        if (!isfinite(f)) { safeStop("arco teste: sem parede na frente"); return; }
        const float targetCm = arcDiagnostic.sideConfirmed ? arcTriggerCm() : ArcTest::SIDE_CHECK_FRONT_CM;
        const float errorCm = f - targetCm;
        if (!arcDiagnostic.sideConfirmed && fabsf(errorCm) <= ArcTest::FRONT_TOLERANCE_CM) {
            const float side = arcDiagnostic.dir > 0 ? l : r;
            if (isfinite(side) && side < ArcTest::SIDE_OPEN_MIN_CM) {
                safeStop("arco teste: lado da curva fechado");
                return;
            }
            arcDiagnostic.sideConfirmed = true;
            arcDiagnostic.corrections = 0;
            Serial.printf("ARCO LADO ABERTO confirmado (%.2fcm com frente=%.2fcm); recuando ate %.1fcm\n",
                          side, f, arcTriggerCm());
            return; // próxima medida mira o ponto de início do arco
        }
        if (arcDiagnostic.sideConfirmed && fabsf(errorCm) <= ArcTest::FRONT_TOLERANCE_CM) {
            motors.setEnabled(true);
            if (!motion.startRollingArc90(90.0f * turnSide, ArcTest::RADIUS_MM)) {
                safeStop("arco teste: falha ao iniciar o arco");
                return;
            }
            Serial.printf("ARCO INICIO: frente %.2fcm (erro %+.2fcm), raio %.0fmm\n", f, errorCm, ArcTest::RADIUS_MM);
            arcDiagnostic.phase = Phase::Arc;
            arcDiagnostic.phaseMs = nowMs;
            lastControlUpdateUs = micros();
            return;
        }
        if (++arcDiagnostic.corrections > ArcTest::MAX_CORRECTIONS + 4) {
            safeStop("arco teste: nao convergiu para a distancia de inicio");
            return;
        }
        const float moveMm = fmaxf(-150.0f, fminf(150.0f, errorCm * 10.0f));
        motors.setEnabled(true);
        if (!motion.startMoveLinear(moveMm)) { safeStop("arco teste: falha ao iniciar a aproximacao"); return; }
        Serial.printf("ARCO APROXIMAR: %+.1fmm (erro %+.2fcm)\n", moveMm, errorCm);
        arcDiagnostic.phase = Phase::Approach;
        arcDiagnostic.phaseMs = nowMs;
        lastControlUpdateUs = micros();
        return;
    }

    if (arcDiagnostic.phase == Phase::Settle) {
        logArcDebug(nowMs);
        if (nowMs - arcDiagnostic.phaseMs >= ArcTest::SETTLE_MS) {
            arcDiagnostic.phase = Phase::Measure;
            arcDiagnostic.phaseMs = nowMs;
        }
        return;
    }

    // Approach ou Arc: laço de controle a cada CONTROL_PERIOD_US.
    if (arcDiagnostic.phase == Phase::Approach && motion.isMovingForward()) {
        const auto front = getLateralSnapshot().frontEstimate(nowMs);
        const float approachTargetCm = arcDiagnostic.sideConfirmed ? arcTriggerCm() : ArcTest::SIDE_CHECK_FRONT_CM;
        if (front.valid && front.distanceCm < approachTargetCm - 1.5f) motion.brakeForObstacle();
    }
    if (arcDiagnostic.phase == Phase::Exit)
        motion.setGuidedLateralSteering(true, motion.getDistanceTravelledMm() < POST_AVOID_MM ? postAvoidYawDeg : 0.0f);
    const uint32_t nowUs = micros();
    const uint32_t elapsedUs = nowUs - lastControlUpdateUs;
    if (elapsedUs < CONTROL_PERIOD_US) return;
    lastControlUpdateUs = nowUs;
    motion.update(static_cast<float>(elapsedUs) / 1000000.0f);
    logArcDebug(nowMs);

    const auto status = motion.getStatus();
    if (status == MotionStatus::Running) return;
    logArcDebug(nowMs, true);
    const auto reason = motion.getFailureReason();
    const bool contact = reason == MotionFailureReason::LeftWheelStalled ||
        reason == MotionFailureReason::RightWheelStalled || reason == MotionFailureReason::MotionTimeout;
    if (arcDiagnostic.phase == Phase::Arc && status != MotionStatus::Succeeded && contact &&
        arcDiagnostic.recoveries < ArcTest::MAX_RECOVERIES) {
        // Contato: guarda o ângulo já feito, recua um pouco e depois completa a curva.
        arcDiagnostic.doneDeg += motion.getTurnAngleDeg() * turnSide;
        ++arcDiagnostic.recoveries;
        motors.setEnabled(true);
        // Ré guiada: mantém o rumo atual (diagonal), até 18 mm/s.
        if (!motion.startGuidedRetreat(ArcTest::RECOVERY_RETREAT_MM)) {
            finishArcDiagnostic("FALHOU ao iniciar o recuo apos contato");
            return;
        }
        Serial.printf("ARCO CONTATO (motivo=%u) com %.1fgraus feitos: recuo %.0fmm, tentativa %u/%u\n",
                      static_cast<unsigned>(reason), arcDiagnostic.doneDeg, ArcTest::RECOVERY_RETREAT_MM,
                      static_cast<unsigned>(arcDiagnostic.recoveries), static_cast<unsigned>(ArcTest::MAX_RECOVERIES));
        arcDiagnostic.phase = Phase::Recover;
        arcDiagnostic.phaseMs = nowMs;
        lastControlUpdateUs = micros();
        return;
    }
    if (arcDiagnostic.phase == Phase::Recover && status == MotionStatus::Succeeded) {
        arcDiagnostic.doneDeg += motion.getTurnAngleDeg() * turnSide;
        const float remainingDeg = 90.0f - arcDiagnostic.doneDeg;
        if (remainingDeg < 5.0f) { finishArcDiagnostic("OK apos recuo"); return; }
        motors.setEnabled(true);
        if (!motion.startRollingArc90(remainingDeg * turnSide, ArcTest::RADIUS_MM)) {
            finishArcDiagnostic("FALHOU ao retomar o arco");
            return;
        }
        Serial.printf("ARCO RETOMADO: faltam %.1fgraus\n", remainingDeg);
        arcDiagnostic.phase = Phase::Arc;
        arcDiagnostic.phaseMs = nowMs;
        lastControlUpdateUs = micros();
        return;
    }
    if (status != MotionStatus::Succeeded) {
        char reason[64];
        snprintf(reason, sizeof(reason), "FALHOU na fase %s, motivo=%u",
                 arcPhaseName(arcDiagnostic.phase), static_cast<unsigned>(motion.getFailureReason()));
        finishArcDiagnostic(reason);
        return;
    }
    if (arcDiagnostic.phase == Phase::Exit) { postAvoidYawDeg = 0.0f; finishArcDiagnostic("OK (arco e saida de 10cm)"); return; }
    if (arcDiagnostic.phase == Phase::Arc) {
        // Igual à missão: reta de saída inclinada para longe da quina interna nos primeiros 40 mm.
        motion.shiftStraightReference(90.0f * turnSide);
        postAvoidYawDeg = -POST_AVOID_DEG * turnSide;
        motors.setEnabled(true);
        if (!motion.startMoveLinear(100.0f)) { finishArcDiagnostic("FALHOU ao iniciar a saida"); return; }
        Serial.printf("ARCO SAIDA: avancando 100mm, primeiros %.0fmm inclinado %+.0fgraus\n", POST_AVOID_MM, postAvoidYawDeg);
        arcDiagnostic.phase = Phase::Exit;
        arcDiagnostic.phaseMs = nowMs;
        lastControlUpdateUs = micros();
        return;
    }
    arcDiagnostic.phase = Phase::Settle;
    arcDiagnostic.phaseMs = nowMs;
}

void publishRobotStatus(uint32_t now, bool force = false) {
    if(!force && now-lastRobotStatusMs<500)return;
    lastRobotStatusMs=now;
    const auto frame=getLateralSnapshot();
    const uint32_t age=frame.ready ? now-frame.sampledAtMs : UINT32_MAX;
    // A bateria vai no status (a cada 0,5 s, com ou sem corrida) para o site mostrar sempre.
    char batteryVoltage[20];
    formatNullableFloat(batteryOn(), latestPowerReading.busVoltageV, batteryVoltage, sizeof(batteryVoltage), 2);
    char packet[560];
    const int length=snprintf(packet,sizeof(packet),
        "{\"type\":\"robot_status\",\"firmware\":\"maze\",\"boot_id\":%lu,"
        "\"remote_enabled\":%s,\"state\":\"%s\",\"width\":%u,\"corner\":%u,\"heading\":%u,\"error_reason\":\"%s\",\"sensor_age_ms\":%lu,\"peak_sensor_age_ms\":%lu,\"recovering_front_echo\":%s,\"front_echo_recoveries\":%u,"
        "\"battery_state\":\"%s\",\"battery_voltage\":%s}",
        static_cast<unsigned long>(remoteBootId),
        MM_REMOTE_MOTION_ENABLED && hardwareReady ? "true" : "false",
        hardwareReady ? remoteState : "error",mazeConfig.cols,
        static_cast<unsigned>(mazeConfig.startCorner),static_cast<unsigned>(mazeConfig.initialHeading),
        lastStopReason,static_cast<unsigned long>(age),static_cast<unsigned long>(peakSensorAgeMs),
        motion.isSensorPaused()?"true":"false",static_cast<unsigned>(frontEchoRecoveries),
        batteryStateName(batteryState()),batteryVoltage);
    if(length>0 && length<static_cast<int>(sizeof(packet)))telemetryClient.publishJson(packet,length);
}

void acknowledgeRemote(const char* id, bool accepted, const char* message) {
    JsonDocument ack;
    ack["type"]="robot_ack";ack["id"]=id;ack["accepted"]=accepted;ack["message"]=message;
    char packet[300];const size_t length=serializeJson(ack,packet,sizeof(packet));
    if(length<sizeof(packet))telemetryClient.publishJson(packet,length);
}

void processRemoteLine(const char* line) {
    RemoteCommand command;
    if(!parseRemoteCommand(line,command))return;
    const char* id=command.id;
    if(command.action==RemoteAction::Stop) {
        safeStop("parada pelo site",mm::EndReason::ManualStop);
        acknowledgeRemote(id,true,"Motores desabilitados");
        publishRobotStatus(millis(),true);return;
    }
    if(!MM_REMOTE_MOTION_ENABLED) {acknowledgeRemote(id,false,"Partida bloqueada: validar alimentacao e ECHO dos sensores");return;}
    if(command.bootId!=remoteBootId) {
        acknowledgeRemote(id,false,"ESP reiniciou; atualize o estado antes da partida");return;
    }
    if(!strcmp(id,previousStartId) || ready || startDelay.pending() || pivotDiagnostic.active() || !hardwareReady) {
        acknowledgeRemote(id,false,"Partida repetida, robo ocupado ou hardware indisponivel");return;
    }
    const int width=command.width,corner=command.corner,heading=command.heading;
    const auto frame=getLateralSnapshot();
    if(!samplingEnabled.load() || !frame.ready || millis()-frame.sampledAtMs>MAX_LATERAL_SAMPLE_AGE_MS ||
       !frame.frontEstimate(millis()).valid || !frame.leftEstimate(millis()).valid || !frame.rightEstimate(millis()).valid) {
        acknowledgeRemote(id,false,"Confira os tres sensores antes de iniciar");return;
    }
    const MazeConfig oldConfig=mazeConfig;
    mazeConfig=makeMazeConfig(width==4?MazeFormat::Maze4x4:width==8?MazeFormat::Maze8x4:MazeFormat::Maze12x4,
        static_cast<MazeCorner>(corner),static_cast<Direction>(heading));
    // Consume the ID even when preparation fails: no automatic start replay.
    strncpy(previousStartId,id,sizeof(previousStartId)-1);
    const bool started=prepareAttempt(true);
    if(!started)mazeConfig=oldConfig;
    acknowledgeRemote(id,started,started?"Missao armada; partida em 5 segundos":"Preparacao recusada; confira o robo");
    publishRobotStatus(millis(),true);
}

void handleRemoteCommands() {
    if(!telemetryClient.connected()) {
        remoteWasConnected=false;
        for(int i=0;i<256 && telemetryClient.readCommandByte()>=0;++i){}
        remoteInputLength=0;droppingRemoteInput=false;
        if(remoteMissionActive)safeStop("Bluetooth desconectado");
        return;
    }
    if(!remoteWasConnected) {
        remoteWasConnected=true;
        // A new link gets a new nonce: old buffered starts cannot run after reconnect.
        remoteBootId=generateTelemetrySessionId();
        publishRobotStatus(millis(),true);
        return;
    }
    for(int count=0;count<256;++count) {
        const int value=telemetryClient.readCommandByte();if(value<0)break;
        const char c=static_cast<char>(value);
        if(c=='\r')continue;
        if(c=='\n') {
            remoteInput[remoteInputLength]=0;
            if(!droppingRemoteInput)processRemoteLine(remoteInput);
            remoteInputLength=0;droppingRemoteInput=false;
        } else if(!droppingRemoteInput) {
            if(remoteInputLength+1<sizeof(remoteInput))remoteInput[remoteInputLength++]=c;
            else {remoteInputLength=0;droppingRemoteInput=true;}
        }
    }
}

void handleSerialCommands() {
    while (Serial.available()) {
        const char command = Serial.read();
        if (command == 'x') { safeStop("parada serial",mm::EndReason::ManualStop); continue; }
        if (command == 'h' || command == '?') {
            Serial.println("g=missao autonoma em5s; x=parar; s=sensores; b=bateria; d=ecos brutos; p=pausar ultrassons; r=retomar sensores; i=teste isolado. Para outra tentativa, reinicie e reposicione.");
            Serial.println("v=teste de giro 90 graus a esquerda; V=90 graus a direita; 5s de espera; piso livre; x cancela.");
            Serial.println("a=teste de curva em arco (raio 100mm) a esquerda; A=a direita; de frente para a parede; 5s de espera; x cancela.");
        } else if (command == 'v' || command == 'V') {
            armPivotDiagnostic(command == 'v' ? 90.0f : -90.0f);
        } else if (command == 'a' || command == 'A') {
            armArcDiagnostic(command == 'a' ? 1 : -1);
        } else if (command == 'p') {
            safeStop("diagnostico: pausar ultrassons");
            samplingEnabled.store(false);
            const uint32_t requestedAt = millis();
            while (!samplingPaused.load() && millis() - requestedAt < 200) delay(1);
            Serial.println(samplingPaused.load()
                ? "ULTRASSONS PAUSADOS; TRIGs LOW; motores OFF. r retoma apenas sensores."
                : "PAUSA SOLICITADA; ainda sem confirmacao da task.");
        } else if (command == 'i') {
            safeStop("diagnostico isolado dos ultrassons");
            samplingEnabled.store(false);
            const uint32_t requestedAt = millis();
            while (!samplingPaused.load() && millis() - requestedAt < 200) delay(1);
            if (!samplingPaused.load()) { Serial.println("DIAG RECUSADO: task nao confirmou pausa."); continue; }
            Serial.println("DIAGNOSTICO ISOLADO: nao mover robo; motores OFF; 10 leituras por sensor.");
            UltrasonicUS100* sensors[] = {&sensorFront, &sensorLeft, &sensorRight};
            const char* labels[] = {"FRENTE", "ESQUERDA", "DIREITA"};
            for (int side = 0; side < 3; ++side) {
                float values[10]{};
                int echoes = 0, accepted = 0;
                for (int sample = 0; sample < 10; ++sample) {
                    delay(80); // quiet interval, with background triggers paused
                    const auto reading = sensors[side]->measure();
                    if (reading.pulseUs) values[echoes++] = reading.pulseUs / 58.0f;
                    if (reading.valid) ++accepted;
                }
                for (int a = 0; a < echoes; ++a)
                    for (int b = a + 1; b < echoes; ++b)
                        if (values[b] < values[a]) { const float v = values[a]; values[a] = values[b]; values[b] = v; }
                if (echoes) {
                    const float median = echoes % 2 ? values[echoes / 2] : (values[echoes / 2 - 1] + values[echoes / 2]) * 0.5f;
                    Serial.printf("ISOLADO %s ecos=%d/10 aceitos=%d/10 min=%.3f mediana=%.3f max=%.3fcm\n",
                        labels[side], echoes, accepted, values[0], median, values[echoes - 1]);
                    Serial.printf("CORRIGIDO %s mediana=%.3fcm offset=%+.3fcm\n", labels[side],
                                  median + sensors[side]->distanceOffsetCm(), sensors[side]->distanceOffsetCm());
                } else Serial.printf("ISOLADO %s sem eco em10leituras\n", labels[side]);
            }
            Serial.println("DIAG ISOLADO FIM: ultrassons seguem PAUSADOS; motores OFF.");
        } else if (command == 'b') {
            if (ready) Serial.println("BATERIA: durante a corrida vale a leitura de antes da largada");
            samplePowerMonitor(millis(), true);
            printBattery();
        } else if (command == 'r') {
            samplingEnabled.store(true);
            Serial.println("ULTRASSONS RETOMADOS; nenhum movimento iniciado.");
        } else if (command == 'd') {
            const auto snapshot = getLateralSnapshot();
            Serial.printf("DIAG amostragem=%s idade=%lums\n", samplingPaused.load() ? "PAUSADA" : "ATIVA",
                          static_cast<unsigned long>(millis() - snapshot.sampledAtMs));
            const UltrasonicReading readings[] = {snapshot.front, snapshot.left, snapshot.right};
            const char* labels[] = {"FRENTE", "ESQUERDA", "DIREITA"};
            for (int i = 0; i < 3; ++i) {
                Serial.printf("%s pulso=%luus bruto=%.2fcm corrigido=%.2fcm estado=%s\n", labels[i],
                    static_cast<unsigned long>(readings[i].pulseUs), readings[i].pulseUs / 58.0f, readings[i].distanceCm,
                    readings[i].valid ? "OK" : (readings[i].tooClose ? "PERTO_DEMAIS" : (readings[i].pulseUs ? "FORA_FAIXA" : "SEM_ECO")));
            }
        } else if (command == 's') {
            const auto snapshot = getLateralSnapshot();
            Serial.printf("SENSORES ready=%u idade=%lums F=%.2f(%u) L=%.2f(%u) R=%.2f(%u) cm; motores=%s\n",
                snapshot.ready, static_cast<unsigned long>(millis() - snapshot.sampledAtMs),
                snapshot.front.distanceCm, snapshot.front.valid, snapshot.left.distanceCm, snapshot.left.valid,
                snapshot.right.distanceCm, snapshot.right.valid, motors.isEnabled() ? "ON" : "OFF");
        } else if (command == 'g') {
            (void)prepareAttempt();
        }
    }
}

}  // namespace

void setup() {
    const bool motorsOK = motors.begin(
        BoardPins::MOTOR_LEFT.in1, BoardPins::MOTOR_LEFT.in2,
        BoardPins::MOTOR_RIGHT.in1, BoardPins::MOTOR_RIGHT.in2,
        BoardPins::MOTOR_NSLEEP, BoardPins::MOTOR_PWM_HZ,
        BoardPins::MOTOR_PWM_BITS);
    Serial.begin(115200);
    remoteBootId=generateTelemetrySessionId();
    telemetryClient.begin();
    delay(100);

    mazeConfig = makeMazeConfig(RunConfig::FORMAT, RunConfig::START, RunConfig::HEADING);
    if (!isValidMazeConfig(mazeConfig)) {
        Serial.println("Configuração de labirinto inválida.");
        return;
    }

    const bool i2cReady = Wire.begin(
        BoardPins::I2C_SDA,
        BoardPins::I2C_SCL
    );

    if (!i2cReady) {
        Serial.println(
            "[ERRO] Falha ao inicializar o barramento I2C."
        );

        return;
    }

    Wire.setClock(BoardPins::I2C_CLOCK_HZ);
    Wire.setTimeOut(20);

    for (int attempt = 0; attempt < 3 && !powerMonitorReady; ++attempt) {
        if (attempt) delay(50);
        powerMonitorReady = beginPowerMonitor();
    }
    if (powerMonitorReady) {
        Serial.println("HU-09: INA226 inicializado.");
        samplePowerMonitor(millis(), true);
    } else {
        Serial.println("HU-09: INA226 sem resposta; nova tentativa a cada leitura com o carrinho parado.");
    }

    const bool leftEncoderOK = encoderLeft.begin(
        BoardPins::ENCODER_LEFT_A, BoardPins::ENCODER_LEFT_B,
        BoardPins::ENCODER_LEFT_INVERT_DIRECTION);
    const bool rightEncoderOK = encoderRight.begin(
        BoardPins::ENCODER_RIGHT_A, BoardPins::ENCODER_RIGHT_B,
        BoardPins::ENCODER_RIGHT_INVERT_DIRECTION);

    // HU-02: verifica se a IMU responde antes de tentar ler seus registradores.
    Wire.beginTransmission(BoardPins::MPU6500_ADDRESS);

    const uint8_t imuProbeStatus = Wire.endTransmission(true);

    bool imuOK = false;

    if (imuProbeStatus == 0) {
        Serial.println("[OK] MPU6500 respondeu no barramento I2C.");

        imuOK = imu.begin(Wire, BoardPins::MPU6500_ADDRESS);

        if (!imuOK) {
            Serial.println(
                "[ERRO] A MPU6500 respondeu, mas sua inicializacao falhou."
            );
        }
    } else {
        Serial.printf(
            "[INFO] MPU6500 nao detectada em 0x%02X (status I2C=%u).\n",
            BoardPins::MPU6500_ADDRESS,
            static_cast<unsigned>(imuProbeStatus)
        );
    }
    const bool frontSensorOK = sensorFront.begin(
        BoardPins::ULTRASONIC_FRONT.trigger, BoardPins::ULTRASONIC_FRONT.echo, SonarSampling::ECHO_TIMEOUT_US) &&
        sensorFront.setDistanceOffsetCm(SensorCalibration::FRONT_OFFSET_CM);
    const bool leftSensorOK = sensorLeft.begin(
        BoardPins::ULTRASONIC_LEFT.trigger, BoardPins::ULTRASONIC_LEFT.echo, SonarSampling::ECHO_TIMEOUT_US) &&
        sensorLeft.setDistanceOffsetCm(SensorCalibration::LEFT_OFFSET_CM);
    const bool rightSensorOK = sensorRight.begin(
        BoardPins::ULTRASONIC_RIGHT.trigger, BoardPins::ULTRASONIC_RIGHT.echo, SonarSampling::ECHO_TIMEOUT_US) &&
        sensorRight.setDistanceOffsetCm(SensorCalibration::RIGHT_OFFSET_CM);

    if (!motorsOK || !leftEncoderOK || !rightEncoderOK || !imuOK ||
        !frontSensorOK || !leftSensorOK || !rightSensorOK) {
        Serial.println("Falha na inicialização dos drivers/sensores.");
        motors.setEnabled(false);
        return;
    }

    esp_err_t nvsStatus = nvs_flash_init();
    if (nvsStatus == ESP_ERR_NVS_NO_FREE_PAGES ||
        nvsStatus == ESP_ERR_NVS_NEW_VERSION_FOUND) {
        if (nvs_flash_erase() != ESP_OK || nvs_flash_init() != ESP_OK) {
            Serial.println("Falha ao inicializar NVS para persistência do mapa.");
            motors.setEnabled(false);
            return;
        }
    } else if (nvsStatus != ESP_OK) {
        Serial.println("Falha ao inicializar NVS para persistência do mapa.");
        motors.setEnabled(false);
        return;
    }

    Serial.println("Calibrando IMU. Mantenha o robô parado.");
    if (!imu.calibrateGyroZ()) {
        Serial.println("Falha na calibração da IMU.");
        motors.setEnabled(false);
        return;
    }

    // Geometria medida e perfil V17 validado em bancada; integração requer teste no labirinto.
    motionConfig.leftCountsPerMm = MechanicalSettings::LEFT_COUNTS_PER_MM;
    motionConfig.rightCountsPerMm = MechanicalSettings::RIGHT_COUNTS_PER_MM;
    motionConfig.wheelTrackMm = MechanicalSettings::WHEEL_TRACK_MM;
    motionConfig.cellSizeMm = static_cast<float>(mazeConfig.cellSizeMm);
    motionConfig.imuYawSign = 1.0f;

    const Pose2D initialPose = {0.0f, 0.0f,
                                initialHeadingRadians(mazeConfig.initialHeading)};
    if (!motion.begin(motionConfig, initialPose)) {
        Serial.println("Falha ao inicializar o MotionController.");
        motors.setEnabled(false);
        return;
    }

    if (!mazeMap.init(mazeConfig.cols, mazeConfig.rows)) {
        Serial.println("Falha ao inicializar o mapa da missão.");
        motors.setEnabled(false);
        return;
    }

    if (xTaskCreatePinnedToCore(lateralSensorTask, "lateral-sensors", 4096,
                                nullptr, 1, nullptr, 0) != pdPASS) {
        Serial.println("Falha ao iniciar a task dos sensores.");
        motors.setEnabled(false);
        return;
    }

    motors.setEnabled(false);
    hardwareReady = true;
    ready = false;
    Serial.printf("Labirinto %ux%u; início=(%u,%u); objetivo=(%u,%u).\n",
                  mazeConfig.rows, mazeConfig.cols,
                  mazeConfig.start.row, mazeConfig.start.col,
                  mazeConfig.goal.row, mazeConfig.goal.col);
    Serial.println("PRONTO E PARADO: g=missao autonoma; v/V=teste de giro; a/A=teste de arco; x=parar; s=sensores; b=bateria; h=ajuda.");
    Serial.println("Perfil de movimento: 60mm/s, aproximacao a20mm/s, giros ate35graus/s; limite 180s. Nenhuma partida automatica.");
}

#include "navigation/MissionRunner.hpp"  // missão autônoma; usa os objetos globais deste arquivo

void loop() {
    handleSerialCommands();
    handleRemoteCommands();
    if (pivotDiagnostic.active()) {
        updatePivotDiagnostic();
        delayMicroseconds(500);
        return;
    }
    if (arcDiagnostic.active()) {
        updateArcDiagnostic();
        delayMicroseconds(500);
        return;
    }
    const uint32_t nowMs = millis();
    const auto ageFrame=getLateralSnapshot();
    if(ageFrame.ready) {
        const uint32_t age=nowMs-ageFrame.sampledAtMs;
        if(age>peakSensorAgeMs)peakSensorAgeMs=age;
    }
    publishRobotStatus(nowMs);
    samplePowerMonitor(nowMs);
    publishTelemetryIfDue(nowMs);

    if (startDelay.consumeIfDue(nowMs)) {
        samplePowerMonitor(nowMs, true);   // última leitura da bateria antes de andar
        attemptStartedMs = nowMs;
        ready = true;
        remoteState = "running";
        Serial.println("TENTATIVA INICIADA; limite180s a partir de agora; x interrompe.");
        nmStart();
    }
    if (!ready) {
        delay(2);
        return;
    }

    if (static_cast<uint32_t>(nowMs - attemptStartedMs) >=
        mazeConfig.attemptTimeoutMs) {
        safeStop("tempo máximo da tentativa excedido");
        return;
    }

    if (nmActive()) nmUpdate(nowMs);
    delayMicroseconds(500);
}
