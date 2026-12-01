#pragma once

#include <stdint.h>

#include "pid_controller.hpp"
#include "odometry.hpp"
#include "../hal/motor_drv8833.hpp"
#include "../hal/encoder_n20.hpp"
#include "../hal/imu_mpu6500.hpp"

enum class MotionStatus : uint8_t {
    Idle,
    Running,
    Succeeded,
    Failed
};

enum class MotionType : uint8_t {
    None,
    ForwardCell,
    TurnLeft90,
    TurnRight90,
    TurnAround180,
    ArcLeft90,
    ArcRight90
};

enum class MotionFailureReason : uint8_t {
    None,
    NotInitialized,
    MotorsDisabled,
    EncoderReadFailed,
    ImuReadFailed,
    InvalidTimeStep,
    MotionTimeout,
    LeftWheelStalled,
    RightWheelStalled,
    Cancelled,
    InvalidDistance,
    SafetyLimit,
    BrakeNotSettled,
    Obstacle,
    WrongDirection
};

struct MotionControllerConfig {
    float leftCountsPerMm;
    float rightCountsPerMm;
    float wheelTrackMm;
    float cellSizeMm;

    float maxLinearSpeedMmS;
    float minLinearSpeedMmS;
    float linearAccelerationMmS2;

    float maxAngularSpeedDegS;
    float minAngularSpeedDegS;
    float angularAccelerationDegS2;
    float turnKpDegPerSecPerDeg;

    float positionToleranceMm;
    float angleToleranceDeg;
    float settledSpeedMmS;
    float settledGyroDegS;

    // Ganho de correção de rumo por yaw da IMU; fatores de encoder são provisórios.
    // Unidade: (mm/s de correcao diferencial) / grau de yaw.
    float straightCorrectionKp;
    // Correção lateral limitada, com entrada filtrada por amostras novas.
    float wallAlignmentKp;
    float wallAlignmentDeadbandMm;

    // Feed-forward aproximado do motor: PWM por mm/s + compensação de atrito
    // estático. Calibrar para cada roda.
    float leftFeedForwardPwmPerMmS;
    float rightFeedForwardPwmPerMmS;
    float leftStaticFrictionPwm;
    float rightStaticFrictionPwm;

    // Sinal a aplicar ao yaw da IMU: +1 ou -1 conforme a montagem.
    float imuYawSign;

    uint32_t forwardTimeoutMs;
    uint32_t turnTimeoutMs;
    uint32_t stallTimeoutMs;
    float stallMinSpeedMmS;

    MotionControllerConfig();
};

struct WheelTravel {
    int32_t leftTicks;
    int32_t rightTicks;
    float leftMm;
    float rightMm;
};

class MotionController {
public:
    MotionController(MotorDRV8833& motors,
                     EncoderN20& leftEncoder,
                     EncoderN20& rightEncoder,
                     IMUMPU6500& imu,
                     Odometry& odometry,
                     PIDController& leftPid,
                     PIDController& rightPid);

    // Chamar após inicializar os drivers e zerar/calibrar sensores.
    // initialPose pode ser (0,0,0) se a referência local começar na largada.
    bool begin(const MotionControllerConfig& config,
               const Pose2D& initialPose);

    // Cada start... inicia uma operação e retorna sem bloquear.
    bool startMoveForwardOneCell();
    bool startMoveBackwardOneCell();
    // Distância assinada em milímetros: positiva avança, negativa dá ré.
    bool startMoveLinear(float signedDistanceMm);
    bool startGuidedRetreat(float distanceMm);

    // Feedback atualizado pelo subsistema de sensores, em milímetros.
    // Leituras inválidas/desatualizadas devem ser enviadas com valid=false.
    void setWallAlignmentFeedback(float leftDistanceMm,
                                  float rightDistanceMm,
                                  bool valid);
    // Rumo e redução de velocidade dos avanços guiados.
    void setGuidedLateralSteering(bool slow, float yawOffsetDeg);
    // May enable during a forward segment; cannot disable mid-segment and accelerate again.
    void setFrontApproachMode(bool enabled);
    bool isFrontApproachMode() const { return frontApproachMode_; }
    // Refine the final centimetres only within the cell-position tolerance.
    bool refineFrontApproachTarget(float frontCm, float previousProgressMm = 0.0f);
    void brakeAtFrontTarget();
    void brakeForObstacle();
    // Positivo gira à esquerda, negativo gira à direita.
    bool startGuidedPivot(float degrees);
    // Gira no lugar até o rumo de referência das retas (ex.: antes da ré no beco).
    // Retorna false sem mover se o erro for menor que minErrorDeg ou maior que maxErrorDeg.
    bool startAlignToReference(float minErrorDeg, float maxErrorDeg = 30.0f);
    // Raio do ponto médio do eixo; positivo gira à esquerda.
    bool startRollingArc90(float degrees, float radiusMm);
    bool startGuidedPivotReturn();
    bool startTurnLeft90();
    bool startTurnRight90();
    bool startTurnAround180(); // meia-volta à direita, como na bancada

    // Chamar periodicamente pela Task_PID_Control (por exemplo, a cada 5 ms).
    void update(float dtSeconds);
    // Brake while continuing encoder/IMU tracking. Resume preserves the target.
    bool setSensorPaused(bool paused);
    bool isSensorPaused() const { return sensorPaused_; }
    bool sensorPauseSettled() const;

    // Interrompe o movimento. Status passa a Failed com motivo Cancelled.
    void stop();
    // Gira o rumo de referência das retas (ex.: +90 depois de uma curva em arco completa).
    void shiftStraightReference(float degrees);

    bool isMovingForward() const { return motionType_ == MotionType::ForwardCell && targetDistanceMm_ > 0; }
    MotionStatus getStatus() const;
    MotionType getMotionType() const;
    MotionFailureReason getFailureReason() const;
    Pose2D getPose() const;
    WheelTravel getWheelTravel() const;
    float getDistanceTravelledMm() const;
    float getLinearTargetMm() const { return targetDistanceMm_; }
    float getTurnAngleDeg() const;
    // Rumo do IMU menos o rumo de referência do corredor (graus; + = virado à esquerda).
    float getHeadingErrorDeg() const;
    bool isBraking() const { return braking_; }
    bool arcPathWarning() const { return arcPathWarning_; }
    uint8_t arcHardLimit() const { return arcHardLimit_; }
    float getArcPathErrorMm() const;
    float getArcExitProgressMm() const;
    float getLeftTargetMmS() const { return lastLeftTargetMmS_; }
    float getRightTargetMmS() const { return lastRightTargetMmS_; }
    float getLeftSpeedMmS() const;
    float getRightSpeedMmS() const;
    float getPidErrorMmS() const;

private:
    bool prepareMotion(MotionType type, uint32_t timeoutMs);
    bool startTurn(float targetAngleDeg, MotionType type);
    void updateForward(float dtSeconds, int32_t leftCount,
                       int32_t rightCount, float leftSpeedMmS,
                       float rightSpeedMmS, uint32_t nowMs);
    void updateArc(float dtSeconds, float leftSpeedMmS, float rightSpeedMmS, uint32_t nowMs);
    void updateTurn(float dtSeconds, float leftSpeedMmS,
                    float rightSpeedMmS, uint32_t nowMs);
    void applyWheelSpeedTargets(float leftTargetMmS,
                                float rightTargetMmS,
                                float leftMeasuredMmS,
                                float rightMeasuredMmS,
                                float dtSeconds, bool brakeLeft = false, bool brakeRight = false,
                                float forwardAssistPwm = 0.0f);
    void beginBrake(uint32_t now, MotionFailureReason reason = MotionFailureReason::None);
    void fail(MotionFailureReason reason);
    void succeed();
    void updateStallTimers(int32_t leftDeltaCount,
                           int32_t rightDeltaCount,
                           uint32_t nowMs);
    bool checkTimeoutAndStall(uint32_t nowMs,
                              float leftTargetMmS,
                              float rightTargetMmS);

    MotorDRV8833& motors_;
    EncoderN20& leftEncoder_;
    EncoderN20& rightEncoder_;
    IMUMPU6500& imu_;
    Odometry& odometry_;
    PIDController& leftPid_;
    PIDController& rightPid_;

    MotionControllerConfig config_{};
    MotionStatus status_ = MotionStatus::Idle;
    MotionType motionType_ = MotionType::None;
    MotionFailureReason failureReason_ = MotionFailureReason::None;
    bool initialized_ = false;
    bool sensorPaused_ = false;
    uint32_t sensorPausedAtMs_ = 0;
    bool braking_ = false;
    bool frontApproachMode_ = false;
    float straightReferenceYawDeg_ = 0;
    uint32_t brakeStartedMs_ = 0, quietSinceMs_ = 0;
    uint32_t lastAngularProgressMs_ = 0;
    float lastAngularProgress_ = 0, currentGyroDps_ = 0;
    float leftIntegralPwm_ = 0, rightIntegralPwm_ = 0;
    MotionFailureReason brakeFailure_ = MotionFailureReason::None;

    int32_t startLeftCount_ = 0;
    int32_t startRightCount_ = 0;
    int32_t previousLeftCount_ = 0;
    int32_t previousRightCount_ = 0;
    uint32_t motionStartedMs_ = 0;
    uint32_t motionTimeoutMs_ = 0;
    uint32_t lastLeftProgressMs_ = 0;
    uint32_t lastRightProgressMs_ = 0;
    uint8_t settledSamples_ = 0;

    float arcRadiusMm_ = 0.0f;
    Pose2D arcStartPose_{};
    bool arcPathWarning_ = false;
    uint8_t arcHardLimit_ = 0; // 1: ângulo; 2: percurso máximo de roda.
    float targetDistanceMm_ = 0.0f;
    float leftWallDistanceMm_ = 0.0f;
    float rightWallDistanceMm_ = 0.0f;
    bool wallAlignmentValid_ = false;
    bool guidedSteering_ = false;
    bool guidedRetreat_ = false;
    bool guidedPivot_ = false;
    bool pivotTrimUsed_ = false;
    float guidedPivotHeadingStepDeg_ = 0.0f;
    float retreatHeadingDeg_ = 0.0f;
    bool guidedLateralSlow_ = false;
    float guidedYawOffsetDeg_ = 0.0f;
    float distanceTravelledMm_ = 0.0f;
    float targetAngleDeg_ = 0.0f;
    float turnAngleDeg_ = 0.0f;
    float lastImuYawDeg_ = 0.0f;
    float turnStartHeadingRad_ = 0.0f;
    float profiledLinearSpeedMmS_ = 0.0f;
    float profiledAngularSpeedDegS_ = 0.0f;
    float lastLeftTargetMmS_ = 0.0f;
    float lastRightTargetMmS_ = 0.0f;
    float lastLeftMeasuredMmS_ = 0.0f;
    float lastRightMeasuredMmS_ = 0.0f;
};
