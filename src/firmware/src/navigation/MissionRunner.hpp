#pragma once

namespace nm {

enum class Phase : uint8_t {
    Idle, Observe, Decide,
    Forward, ForwardRetreat,
    Reverse,
    PivotCenter, Pivot,
    ArcPosition, Arc, ArcRetreat,
    Done
};

constexpr float WALL_MM = 99.0f;
constexpr float OPEN_RUN_MM = 150.0f;       // lateral aberta: leituras acima disso...
constexpr uint8_t OPEN_RUN_SAMPLES = 4;     // ...em pelo menos tantas leituras seguidas da reta            // lado com leitura menor que isso = parede
constexpr float FRONT_WALL_CM = 8.0f;       // frente < 8 cm = parede desta célula
constexpr float FRONT_OPEN_CM = 13.0f;      // frente > 13 cm = aberta
constexpr float SIDE_SENSOR_AHEAD_MM = 85.0f;
constexpr float FRONT_BRAKE_LEAD_CM = 1.0f;
// Recuperações contam por lugar: zeram quando o robô chega a uma célula nova. Antes eram 10
// na tentativa inteira e a tentativa acabava mesmo progredindo (27/11, v13 tentativas 2 e 3).
constexpr uint8_t MAX_RECOVERIES = 8;
constexpr uint8_t MAX_MOVE_RETRIES = 3;
constexpr uint8_t MAX_ARC_RETRIES = 5;
// Leitura de cada lado com o robô centralizado (mediana de 1869 leituras com parede dos dois
// lados, 27/11): os sensores não são simétricos.
// ERRO corrigido (27/11, v17): 4,4/3,3 vinham da média de corridas em que o robô JÁ andava
// deslocado para a direita, então o "centro" mandava ele ficar ~6 mm à direita (o usuário via o
// robô colado na direita). Soma das leituras com parede dos dois lados = ~7,7 cm: centro real
// é a mesma distância dos dois lados.
constexpr float LEFT_CENTRE_CM = 3.85f;
constexpr float RIGHT_CENTRE_CM = 3.85f;
// Só é parede de corredor (referência) até 3 cm além do centro: pontas de parede vistas de
// lado nas aberturas dão 8 cm ou mais e puxavam o robô para cima delas.
constexpr float SIDE_REF_MARGIN_CM = 3.0f;
// 3°/cm não tirava o robô de perto da parede (andava 1,5 cm deslocado, 27/11).
constexpr float CENTRE_GAIN_DEG_PER_CM = 6.0f;
constexpr float CENTRE_MAX_DEG = 10.0f;

struct State {
    bool active = false;
    Phase phase = Phase::Idle;
    int x = 0, y = 0;
    mm::Dir heading = mm::Dir::North;
    mm::Dir next = mm::Dir::North;
    float axleOffsetMm = 0.0f;          // eixo em relação ao centro da célula, no rumo (negativo = antes)
    // Laterais medidas na reta de chegada.
    bool sidesFresh = false;
    uint16_t sampL[24] = {}, sampR[24] = {};
    uint8_t nL = 0, nR = 0;
    uint32_t lastSampleStamp = 0;
    int8_t imuPendingSign = 0;       // deriva vista uma vez: só vale se repetir com o mesmo sinal
    float imuPendingMean = 0.0f;
    // Reta em andamento.
    float moveStartOffsetMm = 0.0f, moveTargetMm = 0.0f, moveDoneMm = 0.0f;
    uint8_t moveRetries = 0;
    bool frontApproachUsed = false;
    float postAvoidDeg = 0.0f;
    float centreFiltered = 0.0f;
    // Ré / giro / arco.
    float reverseMm = 0.0f;
    int turnDir = 0;                    // +1 esquerda, -1 direita
    float arcDoneDeg = 0.0f;
    uint8_t arcRetries = 0;
    Pose2D arcStartPose{};
    // Recuperação.
    Pose2D confirmedPose{};
    float confirmedOffsetMm = 0.0f;
    uint8_t recoveries = 0;
    bool mapCleared = false;
    int pivotFailX = -1, pivotFailY = -1;
    uint8_t pivotFails = 0;
    uint32_t startedMs = 0;
    uint16_t cellsSeen = 0, stalls = 0, pivotFailsTotal = 0, arcContacts = 0;
    uint16_t recoveriesTotal = 0;
    // Rumo pelas paredes: (distância andada, lateral, rumo-corredor) durante a reta.
    uint8_t nH = 0;
    float hS[48] = {}, hL[48] = {}, hR[48] = {}, hE[48] = {};
    uint32_t lastHeadingSampleMs = 0;
    uint32_t lastImuCheckMs = 0;
    uint16_t imuReconfigSeen = 0;
    int recX = -1, recY = -1;           // lugar das recuperações em sequência
    // Para o log: frente e rumo no início de cada tentativa de movimento (o corpo andou?).
    float attemptFrontCm = NAN;
    float attemptStartTravelMm = 0.0f;
    // Tempo gasto em cada célula.
    int cellX = -1, cellY = -1;
    uint32_t cellEnteredMs = 0;
    uint32_t cellMs[16][16] = {};
    // Lista de ocorrências da tentativa, repetida no relatório final.
    uint8_t nInc = 0;
    uint32_t incMs[48] = {};
    char inc[48][96] = {};
};
State s;
nav::MazeSolver solver(mazeMap);

void dirDelta(mm::Dir d, int& dx, int& dy) {
    dx = d == mm::Dir::East ? 1 : d == mm::Dir::West ? -1 : 0;
    dy = d == mm::Dir::South ? 1 : d == mm::Dir::North ? -1 : 0;
}

const char* phaseName(Phase p) {
    switch (p) {
        case Phase::Observe: return "OBSERVAR";
        case Phase::Decide: return "DECIDIR";
        case Phase::Forward: return "RETA";
        case Phase::ForwardRetreat: return "RETA-RE";
        case Phase::Reverse: return "RE";
        case Phase::PivotCenter: return "CENTRAR";
        case Phase::Pivot: return "GIRO";
        case Phase::ArcPosition: return "ARCO-POSICAO";
        case Phase::Arc: return "ARCO";
        case Phase::ArcRetreat: return "ARCO-RE";
        case Phase::Done: return "FIM";
        default: return "-";
    }
}

const char* failureName(MotionFailureReason r) {
    switch (r) {
        case MotionFailureReason::None: return "nenhuma";
        case MotionFailureReason::MotionTimeout: return "sem progresso/tempo esgotado";
        case MotionFailureReason::LeftWheelStalled: return "roda ESQUERDA travada";
        case MotionFailureReason::RightWheelStalled: return "roda DIREITA travada";
        case MotionFailureReason::Cancelled: return "cancelado";
        case MotionFailureReason::SafetyLimit: return "limite de seguranca (giro/desvio demais)";
        case MotionFailureReason::Obstacle: return "obstaculo";
        case MotionFailureReason::WrongDirection: return "roda girou ao contrario";
        case MotionFailureReason::MotorsDisabled: return "motores desligados";
        default: return "outro";
    }
}

float secs() { return (millis() - s.startedMs) / 1000.0f; }

// Registra uma ocorrência: imprime na hora e guarda para o relatório do fim da tentativa.
void incident(const char* fmt, ...) {
    char text[96];
    va_list args;
    va_start(args, fmt);
    vsnprintf(text, sizeof(text), fmt, args);
    va_end(args);
    Serial.printf("NM OCORRENCIA #%u t=%.1fs (%d,%d) rumo=%s: %s\n", s.nInc + 1u, secs(), s.x, s.y,
                  mm::MazeMap::dirStr(s.heading), text);
    if (s.nInc < 48) {
        s.incMs[s.nInc] = millis() - s.startedMs;
        snprintf(s.inc[s.nInc], sizeof(s.inc[0]), "(%d,%d) %s: %s", s.x, s.y, mm::MazeMap::dirStr(s.heading), text);
        ++s.nInc;
    }
}

// Deslocamento lateral pelo sonar (mm; + = robô à direita do centro), NAN sem parede de referência.
float lateralOffsetMm(float l, float r) {
    const bool lr = isfinite(l) && l < LEFT_CENTRE_CM + SIDE_REF_MARGIN_CM;
    const bool rr = isfinite(r) && r < RIGHT_CENTRE_CM + SIDE_REF_MARGIN_CM;
    if (lr && rr) return 5.0f * ((l - LEFT_CENTRE_CM) - (r - RIGHT_CENTRE_CM));
    if (lr) return 10.0f * (l - LEFT_CENTRE_CM);
    if (rr) return 10.0f * (RIGHT_CENTRE_CM - r);
    return NAN;
}

// Leitura atual dos três sonares (tooClose vira 1,5 cm; sem leitura vira NAN).
void currentSonar(float& f, float& l, float& r, bool& lClose, bool& rClose, bool& fClose) {
    const auto frame = getLateralSnapshot();
    const uint32_t now = millis();
    const auto fe = frame.frontEstimate(now), le = frame.leftEstimate(now), re = frame.rightEstimate(now);
    fClose = frame.front.tooClose; lClose = frame.left.tooClose; rClose = frame.right.tooClose;
    f = fClose ? 1.5f : (fe.valid ? fe.distanceCm : NAN);
    l = lClose ? 1.5f : (le.valid ? le.distanceCm : NAN);
    r = rClose ? 1.5f : (re.valid ? re.distanceCm : NAN);
}

// Uma linha por falha, com tudo o que é preciso para entender o que aconteceu.
void logFailure(const char* what) {
    float f, l, r; bool lc, rc, fc;
    currentSonar(f, l, r, lc, rc, fc);
    const auto travel = motion.getWheelTravel();
    const float lat = lateralOffsetMm(l, r);
    // Rodas andaram mas a frente não mudou: as rodas patinaram, o corpo está preso em algo.
    const float wheels = 0.5f * (travel.leftMm + travel.rightMm);
    char body[64] = "";
    if (isfinite(s.attemptFrontCm) && isfinite(f) && fabsf(wheels) > 8.0f) {
        const float bodyMm = (s.attemptFrontCm - f) * 10.0f;   // >0 aproximou da frente
        snprintf(body, sizeof(body), " | corpo andou %.0fmm de %.0fmm das rodas%s", bodyMm, wheels,
                 fabsf(bodyMm) < 0.4f * fabsf(wheels) ? " (PRESO/PATINANDO)" : "");
    }
    Serial.printf("NM FALHA %s em (%d,%d) rumo=%s fase=%s: %s | roda E=%+.1fmm D=%+.1fmm | giro=%+.1fgraus "
                  "| rumo-corredor=%+.1fgraus | pwm E=%d D=%d | F=%.1f L=%.1f R=%.1f cm%s%s%s | lateral=%+.0fmm%s\n",
                  what, s.x, s.y, mm::MazeMap::dirStr(s.heading), phaseName(s.phase),
                  failureName(motion.getFailureReason()), travel.leftMm, travel.rightMm, motion.getTurnAngleDeg(),
                  motion.getHeadingErrorDeg(), motors.lastLeftCommand(), motors.lastRightCommand(),
                  isfinite(f) ? f : -1.0f, isfinite(l) ? l : -1.0f, isfinite(r) ? r : -1.0f,
                  fc ? " (frente ENCOSTADA)" : "", lc ? " (esq ENCOSTADO)" : "", rc ? " (dir ENCOSTADO)" : "",
                  isfinite(lat) ? lat : 0.0f, body);
    incident("FALHA %s: %s, rodas E%+.0f/D%+.0fmm, giro %+.0f, F%.1f L%.1f R%.1f%s", what,
             failureName(motion.getFailureReason()), travel.leftMm, travel.rightMm, motion.getTurnAngleDeg(),
             isfinite(f) ? f : -1.0f, isfinite(l) ? l : -1.0f, isfinite(r) ? r : -1.0f,
             strstr(body, "PRESO") ? " PRESO" : "");
}

// Mapa conhecido em texto (# parede, . aberta, ? desconhecida), para comparar tentativas.
void printMap() {
    Serial.println("NM MAPA (linha 0 = norte; | e - = parede, ? = nao medida):");
    char line[80];
    for (int y = 0; y < mazeMap.height(); ++y) {
        int n = 0;
        for (int x = 0; x < mazeMap.width(); ++x) {
            const mm::Cell* c = mazeMap.get(x, y);
            const char k = !c || !c->isKnown(mm::Dir::North) ? '?' : c->hasWall(mm::Dir::North) ? '-' : ' ';
            n += snprintf(line + n, sizeof(line) - n, "+%c%c%c", k, k, k);
        }
        snprintf(line + n, sizeof(line) - n, "+");
        Serial.printf("NM MAPA %s\n", line);
        n = 0;
        for (int x = 0; x < mazeMap.width(); ++x) {
            const mm::Cell* c = mazeMap.get(x, y);
            const char w = !c || !c->isKnown(mm::Dir::West) ? '?' : c->hasWall(mm::Dir::West) ? '|' : ' ';
            const bool here = x == s.x && y == s.y;
            n += snprintf(line + n, sizeof(line) - n, "%c %c ", w, here ? 'R' : ' ');
        }
        const mm::Cell* c = mazeMap.get(mazeMap.width() - 1, y);
        snprintf(line + n, sizeof(line) - n, "%c", !c || !c->isKnown(mm::Dir::East) ? '?' : c->hasWall(mm::Dir::East) ? '|' : ' ');
        Serial.printf("NM MAPA %s\n", line);
    }
    int n = 0;
    for (int x = 0; x < mazeMap.width(); ++x) {
        const mm::Cell* c = mazeMap.get(x, mazeMap.height() - 1);
        const char k = !c || !c->isKnown(mm::Dir::South) ? '?' : c->hasWall(mm::Dir::South) ? '-' : ' ';
        n += snprintf(line + n, sizeof(line) - n, "+%c%c%c", k, k, k);
    }
    snprintf(line + n, sizeof(line) - n, "+");
    Serial.printf("NM MAPA %s\n", line);
}

// Fecha o tempo da célula anterior e começa a contar a atual.
void trackCellTime() {
    const uint32_t now = millis();
    if (s.cellX >= 0 && s.cellX < 16 && s.cellY >= 0 && s.cellY < 16) s.cellMs[s.cellX][s.cellY] += now - s.cellEnteredMs;
    s.cellX = s.x; s.cellY = s.y; s.cellEnteredMs = now;
}

// Pose completa: posição pelo encoder, rumo pelo IMU contra o corredor, lateral pelo sonar.
void logPose(const char* when) {
    float f, l, r; bool lc, rc, fc;
    currentSonar(f, l, r, lc, rc, fc);
    const float lat = lateralOffsetMm(l, r);
    char latText[24];
    if (isfinite(lat)) snprintf(latText, sizeof(latText), "%+.0fmm", lat); else snprintf(latText, sizeof(latText), "sem ref");
    Serial.printf("NM POSE %s: (%d,%d) rumo=%s eixo=%+.0fmm rumo-corredor=%+.1fgraus lateral=%s | F=%.1f L=%.1f R=%.1f%s%s%s\n",
                  when, s.x, s.y, mm::MazeMap::dirStr(s.heading), s.axleOffsetMm, motion.getHeadingErrorDeg(), latText,
                  isfinite(f) ? f : -1.0f, isfinite(l) ? l : -1.0f, isfinite(r) ? r : -1.0f,
                  fc ? " F-ENCOSTADA" : "", lc ? " E-ENCOSTADO" : "", rc ? " D-ENCOSTADO" : "");
    if (fabsf(motion.getHeadingErrorDeg()) > 4.0f) incident("%s: robo torto %+.1f graus do corredor", when, motion.getHeadingErrorDeg());
    if (isfinite(lat) && fabsf(lat) > 15.0f) incident("%s: robo %s do centro %.0fmm", when, lat > 0 ? "a DIREITA" : "a ESQUERDA", fabsf(lat));
    if (lc || rc) incident("%s: encostado na parede %s", when, lc ? "ESQUERDA" : "DIREITA");
}

void publishCell() {
    if (!telemetryClientReady) return;
    char packet[400];
    const int length = mazeMap.cellPacketJson(s.x, s.y, s.heading, packet, sizeof(packet));
    if (length > 0) telemetryClient.publishMapSnapshot(static_cast<uint8_t>(s.x), static_cast<uint8_t>(s.y),
                                                      packet, length);
}

void setPhase(Phase p) {
    s.phase = p;
}

void controlStep() {
    const uint32_t nowUs = micros();
    const uint32_t elapsedUs = nowUs - lastControlUpdateUs;
    if (elapsedUs >= CONTROL_PERIOD_US) {
        motion.update(static_cast<float>(elapsedUs) / 1000000.0f);
        lastControlUpdateUs = nowUs;
    }
}

// Executa um movimento já iniciado até terminar (usado só na recuperação).
bool runBlocking(uint32_t timeoutMs) {
    lastControlUpdateUs = micros();
    const uint32_t started = millis();
    while (motion.getStatus() == MotionStatus::Running && millis() - started < timeoutMs) {
        controlStep();
        // Continua mandando dados ao site durante a manobra (senão aparece "sem comunicação").
        publishRobotStatus(millis());
        publishTelemetryIfDue(millis());
        delay(1);
    }
    if (motion.getStatus() == MotionStatus::Running) motion.stop();
    return motion.getStatus() == MotionStatus::Succeeded;
}

void finish(bool success, const char* reason) {
    motors.brake();
    motors.setEnabled(false);
    motion.stop();
    s.active = false;
    s.phase = Phase::Done;
    ready = false;
    remoteMissionActive = false;
    remoteState = success ? "completed" : "error";
    if (!success) snprintf(lastStopReason, sizeof(lastStopReason), "%s", reason);
    finishRoute(success ? mm::EndReason::FinishLine : mm::EndReason::Error);
    trackCellTime();
    Serial.printf("NM RESUMO: %s em %.0fs | celulas=%u | travadas na reta=%u | giros falhos=%u | "
                  "contatos no arco=%u | recuperacoes=%u | ocorrencias=%u%s%s\n",
                  success ? "CHEGOU" : "FALHOU", secs(), s.cellsSeen, s.stalls,
                  s.pivotFailsTotal, s.arcContacts, s.recoveriesTotal, s.nInc, success ? "" : " | motivo: ", success ? "" : reason);
    Serial.printf("NM RELATORIO INICIO (%u ocorrencias)\n", s.nInc);
    for (uint8_t i = 0; i < s.nInc; ++i) Serial.printf("NM RELATORIO %2u t=%5.1fs %s\n", i + 1u, s.incMs[i] / 1000.0f, s.inc[i]);
    for (int y = 0; y < mazeMap.height() && y < 16; ++y)
        for (int x = 0; x < mazeMap.width() && x < 16; ++x)
            if (s.cellMs[x][y] > 0) Serial.printf("NM TEMPO (%d,%d) %.1fs\n", x, y, s.cellMs[x][y] / 1000.0f);
    printMap();
    Serial.println("NM RELATORIO FIM");
    if (success) Serial.printf("Objetivo alcançado em (%d, %d). Missao nova concluida.\n", s.x, s.y);
    else Serial.printf("Tentativa interrompida: %s\n", reason);
}

void confirmHere() {
    s.confirmedPose = motion.getPose();
    s.confirmedOffsetMm = s.axleOffsetMm;
    if (s.x != s.cellX || s.y != s.cellY) trackCellTime();
}

// Falha: desvira para o rumo do corredor, volta ao último ponto confirmado e observa de novo.
void recover(const char* reason) {
    if (s.recX != s.x || s.recY != s.y) { s.recX = s.x; s.recY = s.y; s.recoveries = 0; }
    if (s.recoveries >= MAX_RECOVERIES) {
        incident("DESISTIU: %u recuperacoes seguidas neste lugar (%s)", s.recoveries, reason);
        finish(false, reason);
        return;
    }
    ++s.recoveries;
    ++s.recoveriesTotal;
    motion.stop();
    motion.setFrontApproachMode(false);
    motors.brake();
    Serial.printf("NM RECUPERACAO %u/%u neste lugar (total %u): %s\n", s.recoveries, MAX_RECOVERIES, s.recoveriesTotal, reason);
    incident("RECUPERACAO %u/%u: %s", s.recoveries, MAX_RECOVERIES, reason);
    delay(250);
    logPose("antes da recuperacao");
    motors.setEnabled(true);
    const float crooked = motion.getHeadingErrorDeg();
    if (motion.startAlignToReference(3.0f, 100.0f)) {
        const bool ok = runBlocking(5000);
        Serial.printf("NM RECUPERACAO: endireitou %+.1fgraus -> %s (agora %+.1f)\n", crooked, ok ? "ok" : "FALHOU",
                      motion.getHeadingErrorDeg());
        if (!ok) logFailure("RECUPERACAO-ENDIREITAR");
    }
    const Pose2D now = motion.getPose();
    const float advanced = (now.xMm - s.confirmedPose.xMm) * cosf(s.confirmedPose.headingRad) +
                           (now.yMm - s.confirmedPose.yMm) * sinf(s.confirmedPose.headingRad);
    if (isfinite(advanced) && fabsf(advanced) > 8.0f && fabsf(advanced) < 200.0f) {
        motors.setEnabled(true);   // uma falha anterior desliga os motores (v14: "voltou -> motores desligados")
        const bool ok = motion.startMoveLinear(-advanced) && runBlocking(8000);
        Serial.printf("NM RECUPERACAO: voltou %.0fmm ao ultimo ponto confirmado -> %s (andou %.0fmm)\n", advanced,
                      ok ? "ok" : "FALHOU", motion.getDistanceTravelledMm());
        if (!ok) logFailure("RECUPERACAO-VOLTA");
    } else {
        Serial.printf("NM RECUPERACAO: ja estava no ultimo ponto confirmado (diferenca %.0fmm)\n", advanced);
    }
    logPose("depois da recuperacao");
    motors.brake();
    motors.setEnabled(false);
    s.axleOffsetMm = s.confirmedOffsetMm;
    s.sidesFresh = false;
    s.postAvoidDeg = 0.0f;
    setPhase(Phase::Observe);
}

// Com o robô parado, confere o zero do giroscópio. Na v14 (27/11) o rumo passou a correr
// ~2,5 graus/s sozinho no meio da tentativa (parado, com as laterais constantes): o robô
// "corrigia" um giro que não existia e ia para cima da parede. Aqui o zero é refeito e a
// deriva acumulada desde a última conferência sai do rumo.
void imuStillCheck() {
    const uint32_t now = millis();
    if (imu.reconfigCount() != s.imuReconfigSeen) {
        incident("IMU REINICIOU sozinha (%u vezes): reconfigurada", imu.reconfigCount());
        s.imuReconfigSeen = imu.reconfigCount();
    }
    float mean = 0.0f, spread = 0.0f;
    if (!imu.sampleStillGyroZ(150, mean, spread)) { incident("IMU sem leitura ao conferir parado"); return; }
    const float errDps = (mean - static_cast<float>(imu.gyroZBiasRaw())) / 131.0f;
    const float elapsedS = fminf(30.0f, (now - s.lastImuCheckMs) / 1000.0f);
    Serial.printf("NM IMU parado: giro cru media=%.1f espalhamento=%.0f zero=%ld erro=%+.2fgraus/s em %.1fs "
                  "accZ=%d reconfig=%u\n", mean, spread, static_cast<long>(imu.gyroZBiasRaw()), errDps, elapsedS,
                  imu.lastRawAccelZ(), imu.reconfigCount());
    if (abs(imu.lastRawAccelZ()) < 6000) incident("IMU acelerometro Z=%d (esperado ~16384): sensor travado?", imu.lastRawAccelZ());
    // 0,3 graus/s deixava passar 0,23 (zero ruim da calibração da largada, v15 t3): 14 graus em 1 min.
    // A média de 150 amostras parado varia ~0,02 graus/s, então 0,08 é seguro.
    // A "deriva" medida parado trocava de sinal em 85% das checagens seguintes (58 de 68, 01/12):
    // era ruído (carrinho ainda balançando), e cada correção girava o rumo em até 5,7 graus para
    // trás, entortando o carrinho até encostar na parede. Agora o zero só muda se a deriva se
    // repetir com o mesmo sinal, e o rumo não é girado para trás (as paredes corrigem o resto).
    if (spread < 400.0f && fabsf(errDps) > 0.08f) {
        const int8_t sign = errDps > 0.0f ? 1 : -1;
        if (s.imuPendingSign == sign) {
            imu.correctBias(static_cast<int32_t>(lroundf(0.5f * (mean + s.imuPendingMean))), 0.0f);
            MPU6500Reading reading{};
            imu.read(reading);
            incident("IMU DERIVANDO %+.2f graus/s confirmado 2x: zero refeito (rumo nao girado)", errDps);
            s.imuPendingSign = 0;
        } else {
            s.imuPendingSign = sign;
            s.imuPendingMean = mean;
            Serial.printf("NM IMU: deriva %+.2f graus/s vista 1x; so corrige se repetir\n", errDps);
        }
    } else {
        s.imuPendingSign = 0;
    }
    s.lastImuCheckMs = millis();
}

// ---------------------------------------------------------------------------
// OBSERVAR: medição parada e isolada dos três sonares; grava no mapa com as regras.
void observe() {
    imuStillCheck();
    float f = NAN, l = NAN, r = NAN;
    if (!measureAllIsolated(f, l, r)) { recover("sonares nao pausaram para medir"); return; }

    // Frente: < 8 cm parede, > 13 cm aberta, entre os dois ignorada (robô fora do lugar).
    // Não corrige a posição por leituras longas: o feixe largo do HC-SR04 pega pontas de
    // paredes laterais de forma oblíqua (ex.: 24 cm com a frente aberta), 27/11.
    bool frontValid = false, frontWall = false;
    if (isfinite(f) && f < FRONT_WALL_CM) { frontValid = true; frontWall = true; }
    else if (isfinite(f) && f > FRONT_OPEN_CM) { frontValid = true; frontWall = false; }

    if (isfinite(f) && !frontValid) incident("frente ambigua %.1fcm (entre %.0f e %.0f): ignorada", f, FRONT_WALL_CM, FRONT_OPEN_CM);
    bool leftValid = false, rightValid = false, leftWall = false, rightWall = false;
    const char* sideSource = "mapa";
    if (s.sidesFresh) {
        sideSource = "reta";
        // Todas as amostras laterais da reta, em mm, para ver a transição parede/abertura.
        char lt[160] = "", rt[160] = "";
        int n = 0;
        for (uint8_t i = 0; i < s.nL && n < 150; ++i) n += snprintf(lt + n, sizeof(lt) - n, "%u ", s.sampL[i]);
        n = 0;
        for (uint8_t i = 0; i < s.nR && n < 150; ++i) n += snprintf(rt + n, sizeof(rt) - n, "%u ", s.sampR[i]);
        const float mL = s.nL ? medianMm(s.sampL, s.nL) : NAN, mR = s.nR ? medianMm(s.sampR, s.nR) : NAN;
        Serial.printf("NM AMOSTRAS (%d,%d) esq n=%u mediana=%.0f [%s] | dir n=%u mediana=%.0f [%s] (parede < %.0fmm)\n",
                      s.x, s.y, s.nL, mL, lt, s.nR, mR, rt, WALL_MM);
        if (s.nL >= 3) { leftValid = true; leftWall = mL < WALL_MM; }
        if (s.nR >= 3) { rightValid = true; rightWall = mR < WALL_MM; }
        // Abertura por leituras seguidas (como o Grupo 01): perto de uma quina o feixe largo pega a
        // ponta da parede vizinha e algumas leituras caem, puxando a mediana para "parede" numa
        // abertura de verdade. 4 leituras seguidas acima de 15 cm só acontecem com o lado aberto.
        auto openRun = [](const uint16_t* v, uint8_t n) {
            uint8_t run = 0, best = 0;
            for (uint8_t i = 0; i < n; ++i) { run = v[i] > OPEN_RUN_MM ? run + 1 : 0; if (run > best) best = run; }
            return best;
        };
        if (leftValid && leftWall && openRun(s.sampL, s.nL) >= OPEN_RUN_SAMPLES) {
            leftWall = false;
            incident("lado ESQ aberto por %u leituras seguidas acima de %.0fmm (mediana %.0fmm dizia parede)",
                     openRun(s.sampL, s.nL), OPEN_RUN_MM, mL);
        }
        if (rightValid && rightWall && openRun(s.sampR, s.nR) >= OPEN_RUN_SAMPLES) {
            rightWall = false;
            incident("lado DIR aberto por %u leituras seguidas acima de %.0fmm (mediana %.0fmm dizia parede)",
                     openRun(s.sampR, s.nR), OPEN_RUN_MM, mR);
        }
        if (s.nL < 3) incident("lado esquerdo sem amostras suficientes (%u)", s.nL);
        if (s.nR < 3) incident("lado direito sem amostras suficientes (%u)", s.nR);
        // Amostras misturadas (parte parede, parte aberta): leitura duvidosa.
        auto mixed = [](const uint16_t* v, uint8_t n) {
            uint8_t w = 0; for (uint8_t i = 0; i < n; ++i) if (v[i] < WALL_MM) ++w;
            return n >= 3 && w > 0 && w < n;
        };
        if (mixed(s.sampL, s.nL)) incident("amostras ESQ misturadas parede/aberta (mediana %.0fmm)", mL);
        if (mixed(s.sampR, s.nR)) incident("amostras DIR misturadas parede/aberta (mediana %.0fmm)", mR);
    }
    // Encostado na parede da frente (eixo >= 20 mm antes do centro): sensores laterais dentro da célula.
    if (s.axleOffsetMm <= -20.0f) {
        sideSource = "parado";
        if (isfinite(l)) { leftValid = true; leftWall = l * 10.0f < WALL_MM; }
        if (isfinite(r)) { rightValid = true; rightWall = r * 10.0f < WALL_MM; }
    }

    // Regra 1: parede já confirmada não é apagada.
    const mm::Cell* cell = mazeMap.get(s.x, s.y);
    const mm::Dir leftDir = mm::MazeMap::relToAbs(s.heading, mm::Rel::Left);
    const mm::Dir rightDir = mm::MazeMap::relToAbs(s.heading, mm::Rel::Right);
    auto keepWall = [&](mm::Dir d, bool& valid, bool wall) {
        if (valid && !wall && cell && cell->isKnown(d) && cell->hasWall(d)) valid = false;
    };
    // Compara com o que o mapa já sabia: qualquer mudança vira ocorrência.
    auto compare = [&](mm::Dir d, bool valid, bool wall, const char* side) {
        if (!valid || !cell || !cell->isKnown(d)) return;
        if (cell->hasWall(d) != wall)
            incident("leitura %s DIFERENTE do mapa: mapa=%s, agora=%s%s", side, cell->hasWall(d) ? "parede" : "aberta",
                     wall ? "parede" : "aberta", cell->hasWall(d) ? " (mantida parede)" : " (vira parede)");
    };
    compare(s.heading, frontValid, frontWall, "FRENTE");
    compare(leftDir, leftValid, leftWall, "ESQ");
    compare(rightDir, rightValid, rightWall, "DIR");
    keepWall(s.heading, frontValid, frontWall);
    keepWall(leftDir, leftValid, leftWall);
    keepWall(rightDir, rightValid, rightWall);

    mazeMap.updateCell(s.x, s.y, s.heading, frontWall, leftWall, rightWall, frontValid, leftValid, rightValid);
    publishCell();
    Serial.printf("NM CELULA (%d,%d) rumo=%s eixo=%+.0fmm | F=%.1fcm(%s) E=%s D=%s [lados: %s]\n",
                  s.x, s.y, mm::MazeMap::dirStr(s.heading), s.axleOffsetMm, f,
                  frontValid ? (frontWall ? "parede" : "aberta") : "ignorada",
                  leftValid ? (leftWall ? "parede" : "aberta") : "-",
                  rightValid ? (rightWall ? "parede" : "aberta") : "-", sideSource);
    Serial.printf("NM CELULA medida parada: F=%.1f L=%.1f R=%.1f cm\n", f, l, r);
    logPose("observando");
    s.sidesFresh = false;
    ++s.cellsSeen;
    setPhase(Phase::Decide);
}

// ---------------------------------------------------------------------------
void startForward() {
    const float target = fminf(mazeConfig.cellSizeMm + 60.0f, fmaxf(40.0f, mazeConfig.cellSizeMm - s.axleOffsetMm));
    s.moveStartOffsetMm = s.axleOffsetMm;
    s.moveTargetMm = target;
    s.moveDoneMm = 0.0f;
    s.moveRetries = 0;
    s.frontApproachUsed = false;
    s.nL = s.nR = 0;
    s.nH = 0;
    s.lastSampleStamp = 0;
    s.lastHeadingSampleMs = 0;
    s.centreFiltered = 0.0f;
    motion.setFrontApproachMode(false);
    motors.setEnabled(true);
    { float f, l, r; bool a, b, c; currentSonar(f, l, r, a, b, c); s.attemptFrontCm = f; }
    if (!motion.startMoveLinear(target)) { recover("nao iniciou a reta"); return; }
    lastControlUpdateUs = micros();
    Serial.printf("NM RETA: %.0fmm ate o centro da proxima celula\n", target);
    setPhase(Phase::Forward);
}

void startReverse() {
    s.reverseMm = fminf(mazeConfig.cellSizeMm + 60.0f, fmaxf(60.0f, mazeConfig.cellSizeMm + s.axleOffsetMm));
    motion.setFrontApproachMode(false);   // a aproximação lenta (20 mm/s) ficava ligada na ré
    motors.setEnabled(true);
    // Endireita antes de voltar de ré.
    if (motion.startAlignToReference(1.5f)) runBlocking(4000);
    motors.setEnabled(true);
    if (!motion.startMoveLinear(-s.reverseMm)) { recover("nao iniciou a re"); return; }
    lastControlUpdateUs = micros();
    Serial.printf("NM RE: %.0fmm ate o centro da celula anterior\n", s.reverseMm);
    setPhase(Phase::Reverse);
}

void startArcPosition(float frontCm) {
    const float plannedMm = (arcTriggerCm() - frontCm) * 10.0f;   // >0 recua, <0 avança
    motion.setFrontApproachMode(false);
    motors.setEnabled(true);
    if (fabsf(plannedMm) >= 5.0f) {
        // Velocidade normal mantendo o rumo do corredor: a ré guiada (18 mm/s) engasga a roda.
        if (!motion.startMoveLinear(-plannedMm)) { recover("nao iniciou o posicionamento do arco"); return; }
        lastControlUpdateUs = micros();
        Serial.printf("NM ARCO: posicionando %+.0fmm (frente=%.1fcm, inicio=%.1fcm)\n", -plannedMm, frontCm, arcTriggerCm());
        setPhase(Phase::ArcPosition);
    } else {
        setPhase(Phase::ArcPosition);
    }
}

void startArc(float degrees, float radius) {
    motors.setEnabled(true);
    if (!motion.startRollingArc90(degrees * static_cast<float>(s.turnDir), radius)) { recover("nao iniciou o arco"); return; }
    lastControlUpdateUs = micros();
    setPhase(Phase::Arc);
}

// Desloca o robô de lado para o centro do corredor antes de girar no lugar: com o eixo tão
// atrás, ~1 cm fora do centro já faz a quina traseira raspar na parede durante o giro.
// Manobra: anda para frente com inclinação suave (10°) para o lado do centro, endireita e volta
// de ré em linha reta. Girar 20° parado (versão anterior) fazia a quina traseira bater (27/11).
bool shiftToCentre(float offsetMm, float frontCm) {
    const float yawDeg = offsetMm > 0.0f ? 10.0f : -10.0f;   // positivo: deslocar para a esquerda
    const float wantedMm = fabsf(offsetMm) / 0.12f;          // ~12% do avanço vira deslocamento lateral
    const float roomMm = isfinite(frontCm) ? frontCm * 10.0f - 50.0f : 0.0f;
    const float a = fminf(140.0f, fminf(roomMm, fmaxf(60.0f, wantedMm)));
    if (a < 50.0f) {
        Serial.printf("NM CENTRAR DE LADO: sem espaco a frente (frente=%.1fcm)\n", frontCm);
        return false;
    }
    Serial.printf("NM CENTRAR DE LADO: %+.0fmm (anda %.0fmm inclinado %+.0fgraus, endireita, re)\n",
                  offsetMm, a, yawDeg);
    motion.setFrontApproachMode(false);
    motors.setEnabled(true);
    if (!motion.startMoveLinear(a)) return false;
    lastControlUpdateUs = micros();
    const uint32_t started = millis();
    while (motion.getStatus() == MotionStatus::Running && millis() - started < 6000) {
        motion.setGuidedLateralSteering(true, yawDeg);
        controlStep();
        publishRobotStatus(millis());
        publishTelemetryIfDue(millis());
        delay(1);
    }
    if (motion.getStatus() == MotionStatus::Running) motion.stop();
    const float advanced = motion.getDistanceTravelledMm();   // o quanto realmente andou
    motors.setEnabled(true);
    if (motion.startAlignToReference(1.0f, 30.0f)) runBlocking(4000);
    motors.setEnabled(true);
    Serial.printf("NM CENTRAR DE LADO: andou %.0fmm de %.0fmm\n", advanced, a);
    if (advanced < 5.0f) { incident("centrar de lado nao andou"); return false; }
    if (!motion.startMoveLinear(-advanced)) return false;
    const bool ok = runBlocking(6000);
    if (!ok) logFailure("CENTRAR-DE-LADO-RE");
    logPose("depois de centrar de lado");
    return ok;
}

void startPivot() {
    s.axleOffsetMm = 0.0f;
    motors.setEnabled(true);
    logPose("antes do giro");
    if (!motion.startGuidedPivot(90.0f * static_cast<float>(s.turnDir))) { recover("nao iniciou o giro"); return; }
    lastControlUpdateUs = micros();
    setPhase(Phase::Pivot);
}

// DECIDIR: Flood Fill escolhe a próxima célula; a ação depende de onde ela fica.
void decide() {
    solver.setGoal(mazeConfig.goal.col, mazeConfig.goal.row);
    mm::Dir next = s.heading;
    const nav::Decision d = solver.decide(s.x, s.y, s.heading, next);
    if (d == nav::Decision::AtGoal) { finish(true, "objetivo"); return; }
    if (d == nav::Decision::NoPath) {
        if (!s.mapCleared) {
            s.mapCleared = true;
            incident("SEM CAMINHO: alguma parede lida errado fechou o labirinto; mapa apagado");
            printMap();
            mazeMap.init(mazeMap.width(), mazeMap.height());
            Serial.println("NM SEM CAMINHO: mapa limpo para reexplorar");
            setPhase(Phase::Observe);
        } else {
            finish(false, "sem caminho ate o objetivo");
        }
        return;
    }
    s.next = next;
    const uint8_t rel = static_cast<uint8_t>((static_cast<uint8_t>(next) + 4u - static_cast<uint8_t>(s.heading)) & 3u);
    const mm::Cell* cell = mazeMap.get(s.x, s.y);
    Serial.printf("NM DECISAO em (%d,%d): ir para %s (%s)\n", s.x, s.y, mm::MazeMap::dirStr(next),
                  rel == 0 ? "frente" : rel == 1 ? "direita" : rel == 2 ? "tras" : "esquerda");
    if (rel == 0) { startForward(); return; }
    if (rel == 2) { startReverse(); return; }

    s.turnDir = rel == 3 ? 1 : -1;
    const bool frontWall = cell && cell->isKnown(s.heading) && cell->hasWall(s.heading);
    if (frontWall) {
        // Canto com parede na frente: arco aberto. Confere a saída parada (sensores dentro da célula).
        float f = NAN, l = NAN, r = NAN;
        if (!measureAllIsolated(f, l, r) || !isfinite(f)) { recover("sem leitura da frente antes do arco"); return; }
        const float exitCm = s.turnDir > 0 ? l : r;
        if (isfinite(exitCm) && exitCm * 10.0f < WALL_MM) {
            mazeMap.setWall(s.x, s.y, next, true);
            publishCell();
            Serial.printf("NM ARCO cancelado: saida fechada (%.1fcm)\n", exitCm);
            incident("saida do arco lida FECHADA (%.1fcm) ao conferir parado", exitCm);
            setPhase(Phase::Decide);
            return;
        }
        s.arcDoneDeg = 0.0f;
        s.arcRetries = 0;
        startArcPosition(f);
        return;
    }
    // Giro no lugar já falhou 2 vezes aqui (robô fora do centro do corredor): curva em arco,
    // recuando pelo encoder até o ponto de início, se a célula de trás estiver livre.
    const mm::Dir backDir = mm::MazeMap::relToAbs(s.heading, mm::Rel::Back);
    const bool backOpen = cell && cell->isKnown(backDir) && !cell->hasWall(backDir);
    if (s.pivotFails >= 2 && s.pivotFailX == s.x && s.pivotFailY == s.y && backOpen) {
        s.arcDoneDeg = 0.0f;
        s.arcRetries = 0;
        const float startBehindMm = arcTriggerCm() * 10.0f;   // eixo atrás do centro no início do arco
        const float retreatMm = startBehindMm + s.axleOffsetMm;
        Serial.printf("NM GIRO falhou %u vezes aqui: curva em arco recuando %.0fmm\n", s.pivotFails, retreatMm);
        motors.setEnabled(true);
        if (retreatMm > 5.0f && !motion.startGuidedRetreat(retreatMm)) { recover("nao recuou para o arco"); return; }
        lastControlUpdateUs = micros();
        setPhase(Phase::ArcPosition);
        return;
    }
    // Frente aberta: gira no lugar com o eixo no centro da célula (cabe). Fora do centro, centraliza antes.
    float sonarAlongMm = NAN;   // erro do eixo ao longo do rumo medido pelo sonar da frente (+ = atrás do centro)
    {
        float f = NAN, l = NAN, r = NAN;
        if (measureAllIsolated(f, l, r)) {
            // Com o eixo no centro, a frente lê múltiplos de 180 mm (18,0 cm até a parede da célula
            // seguinte). Girando, a quina da frente passa a ~15 mm do poste do canto: 13 mm fora do
            // centro já batia (v17, (0,0): frente 16,7 cm, rodas paradas com PWM no máximo a ~60 graus).
            if (isfinite(f) && f > 8.0f && f < 45.0f) {
                const float fm = f * 10.0f;
                sonarAlongMm = fm - mazeConfig.cellSizeMm * roundf(fm / mazeConfig.cellSizeMm);
                // Eco falso (22-24 cm em (0,1) olhando para leste, sem parede ali) mandava andar ~5 cm
                // e o giro ficava fora do centro. Leitura que não bate com parede dentro de 30 mm é ignorada.
                if (fabsf(sonarAlongMm) > 30.0f) {
                    Serial.printf("NM CENTRO PELA FRENTE: F=%.1fcm nao bate com parede (%+.0fmm): ignorada\n", f, -sonarAlongMm);
                    sonarAlongMm = NAN;
                } else {
                    Serial.printf("NM CENTRO PELA FRENTE: F=%.1fcm -> eixo %+.0fmm do centro\n", f, -sonarAlongMm);
                }
            }
            const bool leftRef = isfinite(l) && l < LEFT_CENTRE_CM + SIDE_REF_MARGIN_CM;
            const bool rightRef = isfinite(r) && r < RIGHT_CENTRE_CM + SIDE_REF_MARGIN_CM;
            float offsetMm = 0.0f;   // positivo: robô deslocado para a direita (longe da parede esquerda)
            if (leftRef && rightRef) offsetMm = 5.0f * ((l - LEFT_CENTRE_CM) - (r - RIGHT_CENTRE_CM));
            else if (leftRef) offsetMm = 10.0f * (l - LEFT_CENTRE_CM);
            else if (rightRef) offsetMm = 10.0f * (RIGHT_CENTRE_CM - r);
            if (fabsf(offsetMm) > 8.0f) {
                if (!shiftToCentre(offsetMm, f)) Serial.println("NM CENTRAR DE LADO: nao corrigiu; girando assim mesmo");
                motors.brake();
            }
        }
    }
    motors.setEnabled(true);
    // Sonar da frente manda quando existe (precisão de ~3 mm); senão, a estimativa do encoder.
    const float moveMm = isfinite(sonarAlongMm) ? sonarAlongMm : -s.axleOffsetMm;
    const float tolMm = isfinite(sonarAlongMm) ? 5.0f : 25.0f;
    if (fabsf(moveMm) > tolMm && fabsf(moveMm) < 200.0f && motion.startMoveLinear(moveMm)) {
        Serial.printf("NM CENTRAR: %+.0fmm antes de girar (%s)\n", moveMm, isfinite(sonarAlongMm) ? "sonar" : "encoder");
        lastControlUpdateUs = micros();
        setPhase(Phase::PivotCenter);
        return;
    }
    startPivot();
}

// Rumo pelas paredes: a distância até a parede lateral muda conforme o robô anda torto
// (dL/ds = -sen(ângulo)). Compensando o quanto o próprio robô girou (o sensor fica 85 mm à
// frente do eixo), a inclinação da reta "distância x andado" dá a direção da parede em relação
// à referência do IMU. A referência é girada para ficar paralela à parede. Antes nada fazia
// isso: um erro de largada ou de giro ficava para sempre e o robô andava torto (27/11).
bool wallSlope(const float* v, float sign, float& relDeg, float& spanMm, uint8_t& used, float& rmsMm) {
    float e0 = NAN;
    double n = 0, sx = 0, sy = 0, sxx = 0, sxy = 0, se = 0, minS = 1e9, maxS = -1e9;
    for (uint8_t i = 0; i < s.nH; ++i) {
        if (!isfinite(v[i])) continue;
        if (!isfinite(e0)) e0 = s.hE[i];
        const float rot = (s.hE[i] - e0) * MechanicalSettings::kPi / 180.0f;
        const double y = v[i] + sign * SIDE_SENSOR_AHEAD_MM * rot;   // tira o efeito do giro do próprio robô
        const double x = s.hS[i];
        n += 1; sx += x; sy += y; sxx += x * x; sxy += x * y; se += s.hE[i];
        if (x < minS) minS = x;
        if (x > maxS) maxS = x;
    }
    used = static_cast<uint8_t>(n);
    spanMm = n > 0 ? static_cast<float>(maxS - minS) : 0.0f;
    if (n < 8 || spanMm < 60.0f) return false;
    const double den = n * sxx - sx * sx;
    if (fabs(den) < 1e-6) return false;
    const double slope = (n * sxy - sx * sy) / den;          // mm de lateral por mm andado
    const double icpt = (sy - slope * sx) / n;
    double ss = 0;
    for (uint8_t i = 0; i < s.nH; ++i) {
        if (!isfinite(v[i])) continue;
        const float rot = (s.hE[i] - e0) * MechanicalSettings::kPi / 180.0f;
        const double r = v[i] + sign * SIDE_SENSOR_AHEAD_MM * rot - (slope * s.hS[i] + icpt);
        ss += r * r;
    }
    rmsMm = static_cast<float>(sqrt(ss / n));
    // Leituras de ponta de parede (aberturas) deixam a reta ruim: rms > 5 mm é descartado
    // (nos logs, ajustes bons dão 2-4 mm; os errados, 6-13 mm).
    if (rmsMm > 5.0f) return false;
    // esquerda: dL/ds = -sen(theta) -> parede = rumo + slope; direita: dR/ds = +sen(theta) -> parede = rumo - slope
    relDeg = static_cast<float>(se / n + (sign > 0 ? 1.0 : -1.0) * slope * 180.0 / MechanicalSettings::kPi);
    return true;
}

void correctHeadingFromWalls() {
    float relL = NAN, relR = NAN, spanL = 0, spanR = 0, rmsL = 0, rmsR = 0;
    uint8_t nL = 0, nR = 0;
    const bool okL = wallSlope(s.hL, 1.0f, relL, spanL, nL, rmsL);
    const bool okR = wallSlope(s.hR, -1.0f, relR, spanR, nR, rmsR);
    float rel = NAN;
    // Dois lados: precisam concordar. Um lado só: precisa de reta longa e limpa.
    if (okL && okR) rel = fabsf(relL - relR) < 5.0f ? 0.5f * (relL + relR) : NAN;
    else if (okL && nL >= 25 && rmsL < 4.5f) rel = relL;
    else if (okR && nR >= 25 && rmsR < 4.5f) rel = relR;
    char a[16] = "-", b[16] = "-", c[16] = "?";
    if (okL) snprintf(a, sizeof(a), "%+.1f", relL);
    if (okR) snprintf(b, sizeof(b), "%+.1f", relR);
    if (isfinite(rel)) snprintf(c, sizeof(c), "%+.1f", rel);
    Serial.printf("NM RUMO PELA PAREDE: esq %s graus (%u amostras, %.0fmm, rms %.1f) dir %s (%u, %.0fmm, rms %.1f) -> parede a %s graus da referencia\n",
                  a, nL, spanL, rmsL, b, nR, spanR, rmsR, c);
    if (!isfinite(rel)) {
        if (okL && okR) incident("rumo pela parede: esq %.1f e dir %.1f discordam, nao corrigiu", relL, relR);
        return;
    }
    // Ruído de uma reta é ~±3 graus: corrige 40% por reta, no máximo 3 graus por vez.
    // Um erro fixo (largada torta, giro impreciso) some em 3-4 retas; ruído não acumula.
    const float step = fmaxf(-3.0f, fminf(3.0f, 0.4f * rel));
    if (fabsf(step) >= 0.3f) {
        motion.shiftStraightReference(step);
        Serial.printf("NM RUMO PELA PAREDE: referencia girada %+.1fgraus (rumo-corredor agora %+.1f)\n", step,
                      motion.getHeadingErrorDeg());
        if (fabsf(rel) > 3.0f) incident("rumo pela parede: referencia estava %+.1f graus torta; corrigido %+.1f", rel, step);
    }
}

// Preso tentando entrar numa célula, mas com os sensores já dentro dela: mede a célula
// dali mesmo. Na v12/v13 o robô ficava até 100 s tentando entrar no beco (1,0) só para
// descobrir que era beco; os sensores já viam as três paredes dele.
bool readAheadWhenStuck(float travelled) {
    const float axle = s.moveStartOffsetMm + travelled;             // eixo em relação ao centro desta célula
    const float sensorInNext = axle + SIDE_SENSOR_AHEAD_MM - mazeConfig.cellSizeMm;   // 0 = centro da próxima
    if (sensorInNext < -60.0f || sensorInNext > 60.0f) return false;
    float f = NAN, l = NAN, r = NAN;
    if (!measureAllIsolated(f, l, r)) return false;
    int dx, dy;
    dirDelta(s.heading, dx, dy);
    const int nx = s.x + dx, ny = s.y + dy;
    if (!mazeMap.get(nx, ny)) return false;
    // Parede da frente da próxima célula fica a 85 mm do centro dela.
    const float frontWallFromNext = sensorInNext + (isfinite(f) ? f * 10.0f : 9999.0f);
    const bool frontValid = isfinite(f) && (fabsf(frontWallFromNext - 85.0f) < 35.0f || frontWallFromNext > 170.0f);
    const bool frontWall = frontValid && frontWallFromNext < 170.0f;
    const bool leftValid = isfinite(l), rightValid = isfinite(r);
    const bool leftWall = leftValid && l * 10.0f < WALL_MM, rightWall = rightValid && r * 10.0f < WALL_MM;
    mazeMap.updateCell(nx, ny, s.heading, frontWall, leftWall, rightWall, frontValid, leftValid, rightValid);
    publishCell();
    Serial.printf("NM PRESO: mediu (%d,%d) de fora (sensores %+.0fmm do centro dela): F=%.1f(%s) E=%s D=%s\n", nx, ny,
                  sensorInNext, f, frontValid ? (frontWall ? "parede" : "aberta") : "ignorada",
                  leftValid ? (leftWall ? "parede" : "aberta") : "-", rightValid ? (rightWall ? "parede" : "aberta") : "-");
    incident("PRESO entrando em (%d,%d): mediu a celula de fora em vez de insistir", nx, ny);
    motion.stop();
    motors.brake();
    // Eixo já passou da divisa: está na célula seguinte (v15: ficava em (0,1) com eixo +127 mm,
    // ou seja, já dentro de (0,0), e tentava "entrar" de novo em laço).
    if (axle > 0.5f * mazeConfig.cellSizeMm) {
        s.x = nx; s.y = ny;
        s.axleOffsetMm = axle - mazeConfig.cellSizeMm;
        Serial.printf("NM PRESO: eixo ja passou da divisa; conta como chegada em (%d,%d), eixo %+.0fmm\n", nx, ny, s.axleOffsetMm);
    } else {
        s.axleOffsetMm = axle;
    }
    s.moveDoneMm = 0.0f;
    s.postAvoidDeg = 0.0f;
    confirmHere();
    setPhase(Phase::Observe);
    return true;
}

// ---------------------------------------------------------------------------
void updateForward(uint32_t nowMs) {
    const auto snapshot = getLateralSnapshot();
    const auto front = snapshot.frontEstimate(nowMs);
    const float travelled = s.moveDoneMm + motion.getDistanceTravelledMm();
    if (motion.getStatus() == MotionStatus::Running) {
        if (!motion.isFrontApproachMode() && front.valid && front.distanceCm <= FrontApproach::START_CM) {
            motion.setFrontApproachMode(true);
            s.frontApproachUsed = true;
        }
        if (motion.isFrontApproachMode() && front.valid &&
            front.distanceCm <= FrontApproach::TARGET_CM + FrontApproach::TOLERANCE_CM + FRONT_BRAKE_LEAD_CM &&
            !motion.isBraking()) {
            // A 35 mm/s o robô passava do ponto e encostava (frente 1,5-2,8 cm na v13): freia 1 cm antes.
            Serial.printf("NM FREIO pela frente: F=%.1fcm, rodas %.0fmm\n", front.distanceCm, travelled);
            motion.brakeAtFrontTarget();
        }
        // Rumo: desvio inicial (depois de arco ou de contato); senão centraliza pelas paredes.
        // Com uma parede só, mantém a distância de centro daquele lado (antes só desviava a < 4 cm
        // e o robô derivava para o lado aberto até bater na ponta da parede seguinte, 27/11).
        const auto lateral = guidedLateralClearance.update(snapshot);
        const auto sl = snapshot.leftEstimate(nowMs), sr = snapshot.rightEstimate(nowMs);
        // Encostado, o sonar fica abaixo do alcance mínimo: vale como 1,5 cm, não como "sem leitura".
        const float leftCm = snapshot.left.tooClose ? 1.5f : (sl.valid ? sl.distanceCm : NAN);
        const float rightCm = snapshot.right.tooClose ? 1.5f : (sr.valid ? sr.distanceCm : NAN);
        const bool leftRef = isfinite(leftCm) && leftCm < LEFT_CENTRE_CM + SIDE_REF_MARGIN_CM;
        const bool rightRef = isfinite(rightCm) && rightCm < RIGHT_CENTRE_CM + SIDE_REF_MARGIN_CM;
        float errorCm = 0.0f;   // positivo: longe da esquerda / perto da direita -> virar à esquerda
        if (leftRef && rightRef)
            errorCm = 0.5f * ((leftCm - LEFT_CENTRE_CM) - (rightCm - RIGHT_CENTRE_CM));
        else if (leftRef) errorCm = leftCm - LEFT_CENTRE_CM;
        else if (rightRef) errorCm = RIGHT_CENTRE_CM - rightCm;
        const float centreDeg = fmaxf(-CENTRE_MAX_DEG, fminf(CENTRE_MAX_DEG, CENTRE_GAIN_DEG_PER_CM * errorCm));
        s.centreFiltered += 0.3f * (centreDeg - s.centreFiltered);
        const bool avoiding = s.postAvoidDeg != 0.0f && motion.getDistanceTravelledMm() < POST_AVOID_MM;
        motion.setGuidedLateralSteering(lateral.slow || avoiding, avoiding ? s.postAvoidDeg : s.centreFiltered);
        // Laterais da próxima célula: quando os sensores passam pelo centro dela.
        const float axle = s.moveStartOffsetMm + travelled;
        const float sensorAtCentre = mazeConfig.cellSizeMm - SIDE_SENSOR_AHEAD_MM;
        // Janela deslocada para depois do centro: o sonar vê a ponta da parede de viés e a
        // leitura chega atrasada, então a abertura só aparece ~5 mm depois do centro.
        const float sampleOffset = axle - sensorAtCentre;
        if (sampleOffset >= -5.0f && sampleOffset <= 35.0f && snapshot.sampledAtMs != s.lastSampleStamp) {
            s.lastSampleStamp = snapshot.sampledAtMs;
            const auto sl = snapshot.leftEstimate(nowMs), sr = snapshot.rightEstimate(nowMs);
            if (sl.valid && s.nL < 24) s.sampL[s.nL++] = static_cast<uint16_t>(sl.distanceCm * 10.0f);
            if (sr.valid && s.nR < 24) s.sampR[s.nR++] = static_cast<uint16_t>(sr.distanceCm * 10.0f);
        }
        // Amostras para medir o rumo pelas paredes (uma por leitura nova do sonar).
        if (snapshot.sampledAtMs != s.lastHeadingSampleMs && s.nH < 48) {
            s.lastHeadingSampleMs = snapshot.sampledAtMs;
            const bool lOk = leftRef && !snapshot.left.tooClose, rOk = rightRef && !snapshot.right.tooClose;
            if (lOk || rOk) {
                s.hS[s.nH] = travelled;
                s.hL[s.nH] = lOk ? leftCm * 10.0f : NAN;
                s.hR[s.nH] = rOk ? rightCm * 10.0f : NAN;
                s.hE[s.nH] = motion.getHeadingErrorDeg();
                ++s.nH;
            }
        }
        controlStep();
        return;
    }
    const auto status = motion.getStatus();
    const auto reason = motion.getFailureReason();
    if (status == MotionStatus::Succeeded) {
        int dx, dy;
        dirDelta(s.heading, dx, dy);
        const float axle = s.moveStartOffsetMm + travelled;   // em relação ao centro da célula de partida
        const bool frontStop = s.frontApproachUsed && front.valid && front.distanceCm < FRONT_WALL_CM;
        if (frontStop && axle < 0.5f * mazeConfig.cellSizeMm) {
            // A parede estava na frente desta mesma célula: não mudou de célula.
            s.axleOffsetMm = -front.distanceCm * 10.0f;
            mazeMap.setWall(s.x, s.y, s.heading, true);
            Serial.printf("NM RETA: parede na frente desta celula (%.1fcm); continua em (%d,%d)\n",
                          front.distanceCm, s.x, s.y);
        } else {
            s.x += dx;
            s.y += dy;
            // Com parede na frente, o sonar dá a posição real do eixo (o encoder escorrega).
            s.axleOffsetMm = frontStop ? -front.distanceCm * 10.0f : axle - mazeConfig.cellSizeMm;
            s.sidesFresh = true;
        }
        if (frontStop) {
            const float encAxle = axle - (s.x != s.cellX || s.y != s.cellY ? mazeConfig.cellSizeMm : 0.0f);
            Serial.printf("NM CHEGADA pela frente: F=%.1fcm -> eixo %+.0fmm (encoder dizia %+.0fmm, diferenca %+.0fmm)\n",
                          front.distanceCm, s.axleOffsetMm, encAxle, s.axleOffsetMm - encAxle);
            if (fabsf(s.axleOffsetMm - encAxle) > 25.0f)
                incident("encoder e sonar discordam %.0fmm na chegada (patinou ou leitura ruim)", s.axleOffsetMm - encAxle);
            if (front.distanceCm < 2.5f) incident("chegou ENCOSTADO na frente (%.1fcm)", front.distanceCm);
        } else {
            Serial.printf("NM CHEGADA pelo encoder: eixo %+.0fmm, frente %.1fcm\n", s.axleOffsetMm,
                          front.valid ? front.distanceCm : -1.0f);
        }
        s.postAvoidDeg = 0.0f;
        correctHeadingFromWalls();
        confirmHere();
        setPhase(Phase::Observe);
        return;
    }
    // Falhou: até 3 vezes recua 15 mm e completa o resto; depois, recuperação geral.
    const bool retryable = reason == MotionFailureReason::LeftWheelStalled ||
        reason == MotionFailureReason::RightWheelStalled || reason == MotionFailureReason::MotionTimeout ||
        reason == MotionFailureReason::Obstacle || reason == MotionFailureReason::SafetyLimit;
    s.moveDoneMm = travelled;
    ++s.stalls;
    logFailure("RETA");
    if (retryable && s.moveRetries < MAX_MOVE_RETRIES) {
        ++s.moveRetries;
        // Roda direita travada = contato à direita: a próxima tentativa sai inclinada para a esquerda.
        if (reason == MotionFailureReason::RightWheelStalled) s.postAvoidDeg = POST_AVOID_DEG;
        else if (reason == MotionFailureReason::LeftWheelStalled) s.postAvoidDeg = -POST_AVOID_DEG;
        motors.setEnabled(true);
        const float back = s.moveStartOffsetMm + travelled < -20.0f ? 0.0f : 15.0f; // largada encostada: sem ré
        if (back > 0.0f && motion.startGuidedRetreat(back)) {
            lastControlUpdateUs = micros();
            Serial.printf("NM RETA TRAVOU (motivo=%u) com %.0fmm: re 15mm e retoma (%u/%u)\n",
                          static_cast<unsigned>(reason), travelled, s.moveRetries, MAX_MOVE_RETRIES);
            setPhase(Phase::ForwardRetreat);
            return;
        }
        setPhase(Phase::ForwardRetreat);   // sem ré: retoma direto
        return;
    }
    if (readAheadWhenStuck(travelled)) return;
    recover("reta travou repetidas vezes");
}

void updateForwardRetreat() {
    if (motion.getStatus() == MotionStatus::Running) { controlStep(); return; }
    if (motion.getStatus() == MotionStatus::Succeeded) s.moveDoneMm += motion.getDistanceTravelledMm();
    const float remaining = s.moveTargetMm - s.moveDoneMm;
    if (remaining < 10.0f) { motion.stop(); setPhase(Phase::Forward); return; }
    motors.setEnabled(true);
    { float f, l, r; bool a, b, c; currentSonar(f, l, r, a, b, c); s.attemptFrontCm = f; }
    if (!motion.startMoveLinear(fminf(remaining, mazeConfig.cellSizeMm + 60.0f))) { recover("nao retomou a reta"); return; }
    if (s.frontApproachUsed) motion.setFrontApproachMode(true);
    lastControlUpdateUs = micros();
    setPhase(Phase::Forward);
}

void updateReverse() {
    if (motion.getStatus() == MotionStatus::Running) { controlStep(); return; }
    if (motion.getStatus() != MotionStatus::Succeeded) { logFailure("RE"); recover("re falhou"); return; }
    // A ré no beco sai torta (até ~7°, 27/11): endireita antes de observar e girar.
    const float crookedDeg = motion.getTurnAngleDeg();
    motors.setEnabled(true);
    const bool aligned = motion.startAlignToReference(1.5f, 30.0f) && runBlocking(4000);
    Serial.printf("NM RE terminou: giro na re %+.1fgraus, rumo-corredor agora %+.1fgraus -> %s\n", crookedDeg,
                  motion.getHeadingErrorDeg(), aligned ? "endireitada" : "ja estava reta (ou nao endireitou)");
    if (fabsf(crookedDeg) > 4.0f) incident("re saiu torta %+.1f graus", crookedDeg);
    int dx, dy;
    dirDelta(s.heading, dx, dy);
    s.x -= dx;
    s.y -= dy;
    s.axleOffsetMm = 0.0f;
    confirmHere();
    setPhase(Phase::Observe);   // laterais desta célula já estão no mapa; frente é reconferida
}

void updatePivotCenter() {
    if (motion.getStatus() == MotionStatus::Running) { controlStep(); return; }
    if (motion.getStatus() != MotionStatus::Succeeded) {
        logFailure("CENTRAR");
        // Ajuste curto (até ~20 mm) que não saiu do lugar: o N20 não arranca para tão pouco.
        // Na v18 isso virou 5 recuperações seguidas e o fim da tentativa; gira assim mesmo.
        if (fabsf(motion.getLinearTargetMm()) <= 20.0f) {
            incident("ajuste de centro de %.0fmm nao andou; girando assim mesmo", motion.getLinearTargetMm());
            motion.stop();
            startPivot();
            return;
        }
        recover("nao centralizou antes do giro");
        return;
    }
    startPivot();
}

void updatePivot() {
    if (motion.getStatus() == MotionStatus::Running) { controlStep(); return; }
    if (motion.getStatus() != MotionStatus::Succeeded) {
        // O giro chega a ~88-89° mas o ajuste final (tolerância 1,2°) pede às rodas ~5-10 mm/s,
        // o N20 engasga e o controle declara falha. Desfazer isso na recuperação fazia o robô
        // voltar a apontar para o bolsão e repetir o giro em laço (27/11). Passou de 80°: está feito;
        // a referência vai para a direção nova e a reta seguinte corrige o resto pelo IMU.
        const float turned = motion.getTurnAngleDeg() * static_cast<float>(s.turnDir);
        if (turned > 80.0f) {
            motion.stop();
            motion.shiftStraightReference(90.0f * static_cast<float>(s.turnDir));
            Serial.printf("NM GIRO aceito com %.1fgraus (ajuste final engasgou)\n", turned);
            logPose("depois do giro");
            s.heading = s.next;
            s.pivotFails = 0;
            confirmHere();
            setPhase(Phase::Observe);
            return;
        }
        ++s.pivotFailsTotal;
        logFailure("GIRO");
        // Retoma do ângulo onde parou (até 3 vezes): gira a referência para a direção nova e
        // alinha até ela. Antes a recuperação desvirava tudo e recomeçava do zero (27/11).
        const float dirF = static_cast<float>(s.turnDir);
        for (uint8_t attempt = 1; attempt <= 3; ++attempt) {
            motion.stop();
            motion.shiftStraightReference(90.0f * dirF);
            motors.setEnabled(true);
            const bool ok = motion.startAlignToReference(1.5f, 100.0f) && runBlocking(5000);
            Serial.printf("NM GIRO retomado (%u/3): %s\n", attempt, ok ? "completou" : "parou de novo");
            if (ok) {
                s.heading = s.next;
                s.pivotFails = 0;
                confirmHere();
                setPhase(Phase::Observe);
                return;
            }
            logFailure("GIRO-RETOMADA");
            motion.shiftStraightReference(-90.0f * dirF);   // devolve a referência antes de tentar de novo
        }
        if (s.pivotFailX == s.x && s.pivotFailY == s.y) ++s.pivotFails;
        else { s.pivotFailX = s.x; s.pivotFailY = s.y; s.pivotFails = 1; }
        recover("giro falhou");
        return;
    }
    s.pivotFails = 0;
    s.heading = s.next;
    confirmHere();
    logPose("depois do giro");
    setPhase(Phase::Observe);   // mede a frente nova com o eixo no centro
}

void updateArcPosition() {
    if (motion.getStatus() == MotionStatus::Running) { controlStep(); return; }
    if (motion.getStatus() == MotionStatus::Failed && motion.getFailureReason() != MotionFailureReason::None &&
        motion.getFailureReason() != MotionFailureReason::Cancelled) {
        logFailure("ARCO-POSICAO");
        recover("posicionamento do arco falhou");
        return;
    }
    s.arcStartPose = motion.getPose();
    logPose("inicio do arco");
    startArc(90.0f, ArcTest::RADIUS_MM);
}

void finishArc() {
    const float dirF = static_cast<float>(s.turnDir);
    const Pose2D pose = motion.getPose();
    const float exitHeading = s.arcStartPose.headingRad + dirF * MechanicalSettings::kPi * 0.5f;
    const float exitProgress = (pose.xMm - s.arcStartPose.xMm) * cosf(exitHeading) +
                               (pose.yMm - s.arcStartPose.yMm) * sinf(exitHeading);
    motion.shiftStraightReference(90.0f * dirF);
    if (90.0f - s.arcDoneDeg > 2.0f) {
        // Parou antes de 90° (encostado na quina): recua 15 mm e gira só o que falta,
        // para seguir reto no corredor novo em vez de ficar torto e preso.
        motors.setEnabled(true);
        if (motion.startGuidedRetreat(15.0f)) runBlocking(3000);
        motors.setEnabled(true);
        if (motion.startAlignToReference(1.5f, 30.0f)) runBlocking(4000);
        Serial.printf("NM ARCO completado girando no lugar (faltavam %.1fgraus)\n", 90.0f - s.arcDoneDeg);
    }
    if (s.arcRetries == 0 && exitProgress > 40.0f && exitProgress < 130.0f) {
        arcLearnedRadiusMm = fminf(100.0f, fmaxf(60.0f, 0.5f * arcLearnedRadiusMm + 0.5f * exitProgress));
    }
    s.heading = s.next;
    // O arco começou com o eixo no centro lateral: na direção nova, o eixo está "avanço" à frente do centro.
    s.axleOffsetMm = isfinite(exitProgress) ? exitProgress : 90.0f;
    s.postAvoidDeg = -POST_AVOID_DEG * dirF;
    confirmHere();
    logPose("fim do arco");
    if (s.arcRetries > 0) incident("arco com %u contatos, terminou com eixo %.0fmm", s.arcRetries, exitProgress);
    Serial.printf("NM ARCO feito: %+.1fgraus, %u contatos, eixo %.0fmm na direcao nova; proxima curva inicia com frente=%.1fcm\n",
                  s.arcDoneDeg, s.arcRetries, exitProgress, arcTriggerCm());
    // A saída já foi conferida antes do arco: segue direto para a decisão (sem observar daqui).
    setPhase(Phase::Decide);
}

void updateArc() {
    if (motion.getStatus() == MotionStatus::Running) { controlStep(); return; }
    const float dirF = static_cast<float>(s.turnDir);
    s.arcDoneDeg += motion.getTurnAngleDeg() * dirF;
    if (motion.getStatus() == MotionStatus::Succeeded || 90.0f - s.arcDoneDeg < 15.0f) { finishArc(); return; }
    // Contato: recua 15 mm mantendo o rumo e completa com o arco um pouco mais aberto.
    ++s.arcContacts;
    logFailure("ARCO");
    if (s.arcRetries >= MAX_ARC_RETRIES) { recover("arco travou repetidas vezes"); return; }
    ++s.arcRetries;
    motors.setEnabled(true);
    if (!motion.startGuidedRetreat(15.0f)) { recover("nao recuou depois de contato no arco"); return; }
    lastControlUpdateUs = micros();
    Serial.printf("NM ARCO CONTATO com %.1fgraus: re 15mm (%u/%u)\n", s.arcDoneDeg, s.arcRetries, MAX_ARC_RETRIES);
    setPhase(Phase::ArcRetreat);
}

void updateArcRetreat() {
    if (motion.getStatus() == MotionStatus::Running) { controlStep(); return; }
    s.arcDoneDeg += motion.getTurnAngleDeg() * static_cast<float>(s.turnDir);
    const float remaining = 90.0f - s.arcDoneDeg;
    if (remaining < 15.0f) { finishArc(); return; }
    startArc(remaining, fminf(130.0f, ArcTest::RADIUS_MM + 15.0f * s.arcRetries));
}

}  // namespace nm

namespace {  // mesmo namespace anônimo das declarações no main.cpp
bool nmActive() { return nm::s.active; }
void nmReset() { nm::s.active = false; nm::s.phase = nm::Phase::Idle; }
}  // namespace

void nmStart() {
    nm::s = nm::State{};
    nm::s.active = true;
    nm::s.startedMs = millis();
    nm::s.lastImuCheckMs = millis();
    nm::s.imuReconfigSeen = imu.reconfigCount();
    nm::s.x = mazeConfig.start.col;
    nm::s.y = mazeConfig.start.row;
    nm::s.heading = mazeConfig.initialHeading;
    nm::s.axleOffsetMm = -RunConfig::START_BEHIND_CENTER_MM;   // traseira encostada na parede de largada
    nm::confirmHere();
    nm::setPhase(nm::Phase::Observe);
    Serial.printf("NM INICIO em (%d,%d) rumo=%s; objetivo (%u,%u)\n", nm::s.x, nm::s.y,
                  mm::MazeMap::dirStr(nm::s.heading), mazeConfig.goal.col, mazeConfig.goal.row);
}

void nmUpdate(uint32_t nowMs) {
    using nm::Phase;
    static Phase lastLogged = Phase::Idle;
    static uint32_t lastDebugMs = 0;
    if (nm::s.phase != lastLogged || nowMs - lastDebugMs >= 100) {
        lastLogged = nm::s.phase;
        lastDebugMs = nowMs;
        const auto frame = getLateralSnapshot();
        const auto f = frame.frontEstimate(nowMs), l = frame.leftEstimate(nowMs), r = frame.rightEstimate(nowMs);
        const auto travel = motion.getWheelTravel();
        // Campos: t ms | fase | celula | rumo | eixo mm | sonares cm (-1 sem leitura, enc = encostado)
        // | rodas mm | velocidade medida/pedida mm/s | pwm | giro do movimento | rumo-corredor | freio
        // | aproximacao lenta | idade do sonar ms | bateria V | status/falha do movimento.
        Serial.printf("NMDBG t=%lu fase=%s cel=(%d,%d) rumo=%s eixo=%.0f F=%.1f%s L=%.1f%s R=%.1f%s encE=%.1f encD=%.1f "
                      "velE=%.0f/%.0f velD=%.0f/%.0f pwmE=%d pwmD=%d ang=%.2f rc=%.1f frear=%u lento=%u idade=%lu bat=%.2f gz=%d zero=%ld st=%u mot=%u\n",
                      static_cast<unsigned long>(nowMs - attemptStartedMs), nm::phaseName(nm::s.phase),
                      nm::s.x, nm::s.y, mm::MazeMap::dirStr(nm::s.heading), nm::s.axleOffsetMm,
                      f.valid ? f.distanceCm : -1.0f, frame.front.tooClose ? "enc" : "",
                      l.valid ? l.distanceCm : -1.0f, frame.left.tooClose ? "enc" : "",
                      r.valid ? r.distanceCm : -1.0f, frame.right.tooClose ? "enc" : "",
                      travel.leftMm, travel.rightMm, motion.getLeftSpeedMmS(), motion.getLeftTargetMmS(),
                      motion.getRightSpeedMmS(), motion.getRightTargetMmS(), motors.lastLeftCommand(),
                      motors.lastRightCommand(), motion.getTurnAngleDeg(), motion.getHeadingErrorDeg(),
                      motion.isBraking() ? 1u : 0u, motion.isFrontApproachMode() ? 1u : 0u,
                      static_cast<unsigned long>(frame.ready ? nowMs - frame.sampledAtMs : 9999),
                      powerReadingValid ? latestPowerReading.busVoltageV : -1.0f,
                      imu.lastRawGyroZ(), static_cast<long>(imu.gyroZBiasRaw()),
                      static_cast<unsigned>(motion.getStatus()), static_cast<unsigned>(motion.getFailureReason()));
    }
    switch (nm::s.phase) {
        case Phase::Observe: nm::observe(); break;
        case Phase::Decide: nm::decide(); break;
        case Phase::Forward: nm::updateForward(nowMs); break;
        case Phase::ForwardRetreat: nm::updateForwardRetreat(); break;
        case Phase::Reverse: nm::updateReverse(); break;
        case Phase::PivotCenter: nm::updatePivotCenter(); break;
        case Phase::Pivot: nm::updatePivot(); break;
        case Phase::ArcPosition: nm::updateArcPosition(); break;
        case Phase::Arc: nm::updateArc(); break;
        case Phase::ArcRetreat: nm::updateArcRetreat(); break;
        default: break;
    }
}
