#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "DroneControlContract.h"
#include "DroneConfig.generated.h"

USTRUCT(BlueprintType)
struct FRewardWeights
{
    GENERATED_BODY()

    UPROPERTY(EditAnywhere, Category="Rewards")
    float DistanceToTargetFactor = 0.3f;

    UPROPERTY(EditAnywhere, Category="Rewards")
    float VelocityAlignmentFactor = 0.22f;

    UPROPERTY(EditAnywhere, Category="Rewards")
    float StabilityFactor = 0.32f;

    UPROPERTY(EditAnywhere, Category="Rewards")
    float FacingTargetFactor = 0.24f;

    /**
     * Scales the time-efficiency bonus awarded at the moment of success (jackpot).
     * Bonus = TimeEfficiencyRewardScale * (1 - TimeInEpisode / MaxEpisodeTime).
     * Fast arrivals earn the full multiplier; slow arrivals earn near-zero.
     * Because the bonus only fires on legitimate success, early termination exploitation
     * (crashing intentionally to skip the penalty) is not possible.
     * Set to 0 to disable. Recommended range: 5-20.
     */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float TimeEfficiencyRewardScale = 10.f;

    UPROPERTY(EditAnywhere, Category="Rewards")
    float BoundsPenalty = -5.f;

    UPROPERTY(EditAnywhere, Category="Rewards")
    float CrashPenalty = -10.f;

    UPROPERTY(EditAnywhere, Category="Rewards")
    float SuccessReward = 10.f;

    /** One-shot jackpot added to PendingReward on SUCCESS (before episode reset). */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float SuccessJackpotReward = 150.f;

    UPROPERTY(EditAnywhere, Category="Rewards")
    float JitterPenaltyFactor = -0.03f;

    UPROPERTY(EditAnywhere, Category="Rewards")
    float AngularVelocityPenaltyFactor = -0.06f;

    /** Extra yaw-specific spin penalty (deg/s around local Z) to prevent reward farming by spinning in place. */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float YawAngularVelocityPenaltyFactor = -0.10f;

    /** Legacy — merged into OverspeedSoftPenaltyFactor. Keep at 0. */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float SpeedTrapPenaltyFactor = 0.f;

    /**
     * Quadratic overspeed penalty vs desired/profile speed: Factor * ((speed - ref) / ref)^2.
     * Derived from legacy SpeedTrap at 110% of limit (~-9.0).
     */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float OverspeedSoftPenaltyFactor = -4.f;

    /**
     * Rewards tracking DesiredSpeed during transit: Factor * (1 - |speed - desired| / desired).
     */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float SpeedTrackingRewardFactor = 0.50f;

    /**
     * Quadratic penalty for roll/pitch tilt above MaxAllowedTiltDeg: Factor * ((excess) / cap)^2.
     */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float TiltExcessPenaltyFactor = -4.f;

    /**
     * Global multiplier for all sensor/obstacle proximity penalties.
     * 1.0 = default tuning. Increase to teach more aggressive avoidance;
     * decrease if the drone stops pursuing targets near obstacles entirely.
     */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float ObstaclePenaltyFactor = 1.0f;

    /** Penalizes average thrust output to encourage efficient hovering and transit. */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float EffortPenaltyFactor = -0.06f;

    /** Penalizes roll/pitch rate above MaxRollPitchRateDegPerSec (local body rates). */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float TiltRatePenaltyFactor = -0.18f;

    /** Penalizes rapid changes in roll/pitch orientation (helps suppress left-right wobble). */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float OrientationJitterPenaltyFactor = -0.04f;

    /**
     * Penalizes yaw “heading drift” (how much yaw changes between RL steps)
     * when no explicit look-at heading instruction is being used.
     * This reduces “spinning top” chaos in Phase 1 without forcing a fixed compass heading.
     */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float HeadingDriftPenaltyFactor = -0.05f;

    /** Detached-thruster-only recovery reward (encourages stable hover and control under asymmetry). */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float DetachedRecoveryRewardFactor = 0.25f;

    /** Per-step reward for reducing |target.Z - drone.Z| (see AltitudeProgressRefCm). */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float AltitudeProgressFactor = 0.18f;

    /** Bonus for positive world-Z velocity when target is above (ClimbHintMinAltitudeErrorCm). */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float ClimbHintFactor = 0.10f;

    /**
     * Continuous bonus (same units as other per-tick reward terms before *DeltaTime) when inside
     * TargetCenteringOuterRadiusCm. Scales from full at/below inner radius to near-zero at the outer ring
     * (smoothstep), so the agent is pushed toward the goal center instead of orbiting the edge.
     */
    UPROPERTY(EditAnywhere, Category="Rewards", meta=(ClampMin="0"))
    float TargetCenteringFactor = 0.18f;

    /**
     * Per-step penalty for failing to utilize the commanded speed budget during transit
     * (outside SpeedUtilizationFadeRadius). The NN learns to fly AT the speed limit by
     * avoiding this penalty.
     * Penalty = - (1.0 - (CurrentSpeed / SpeedLimit)) * ForwardAlignment * TransitPhase * SpeedDeficitPenaltyFactor.
     * Only active when EpisodeSpeedLimit > 1. Set to 0 to disable.
     */
    UPROPERTY(EditAnywhere, Category="Rewards")
    float SpeedDeficitPenaltyFactor = -0.25f;
};

UCLASS()
class MYPROJECT_API UDroneConfig : public UDataAsset
{
    GENERATED_BODY()

public:
    // Removed MaxSpeed, use MaxAllowedSpeed below

    UPROPERTY(EditAnywhere, Category="Drone")
    float MaxAngularSpeed = 5.f;

    UPROPERTY(EditAnywhere, Category="Training")
    float MaxEpisodeTime = 60.f;

    UPROPERTY(EditAnywhere, Category="Training")
    float CurriculumBlend = 1.0f;

    /**
     * Phase 1 only: per-episode probability of assigning an explicit look-at (same world point as
     * EpisodeLookAtTarget). Otherwise commander look-at is cleared and yaw objectives use velocity heading.
     */
    UPROPERTY(EditAnywhere, Category="Training|Phase1", meta=(ClampMin="0", ClampMax="1"))
    float Phase1ExplicitLookAtChance = 0.5f;

    // --- Phase 2: Fixed Yaw + speed curriculum (easing for Z-stall / slow transit) ---

    /**
     * Upper bound (cm/s) when sampling EpisodeSpeedLimit in Phase 2 (still uses MinTrainingSpeedLimit as floor).
     * Prevents early Phase-2 episodes from drawing 1500–2000 cm/s limits before 3D closure is reliable.
     */
    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0"))
    float Phase2MaxSampledSpeedLimitCm = 800.f;

    /** No-progress truncation time (seconds) in Phase 2. <= 0 uses global NoProgressTimeout. */
    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0"))
    float Phase2NoProgressTimeout = 9.0f;

    /** 3D progress epsilon (cm) for no-progress in Phase 2. <= 0 uses global ProgressDistanceEpsilonCm. */
    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0"))
    float Phase2ProgressDistanceEpsilonCm = 28.f;

    /** Braking distance override in Phase 2. <= 0 uses BrakingStartDistanceCm. */
    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0"))
    float Phase2BrakingStartDistanceCm = 0.f;

    /** Speed-demand fade radius override in Phase 2. <= 0 uses SpeedUtilizationFadeRadius. */
    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0"))
    float Phase2SpeedUtilizationFadeRadius = 0.f;

    /** stayAloft altitude window override in Phase 2. <= 0 uses StayAloftMaxAltitudeDiffCm. */
    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0"))
    float Phase2StayAloftMaxAltitudeDiffCm = 0.f;

    /** Multiplier on AltitudeProgressFactor during Phase 2. */
    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0.1"))
    float Phase2AltitudeProgressMultiplier = 1.5f;

    /** Multiplier on ClimbHintFactor during Phase 2. */
    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0.1"))
    float Phase2ClimbHintMultiplier = 2.0f;

    /**
     * Scales distPenalty while target is above the drone in the approach shell (Phase 2 only).
     * Reduces punishment for slow climb when XY is already decent.
     */
    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0", ClampMax="1"))
    float Phase2BelowTargetDistPenaltyScale = 0.55f;

    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0"))
    float Phase2BelowTargetDistPenaltyMinZErrCm = 80.f;

    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0"))
    float Phase2BelowTargetDistPenaltyMaxZErrCm = 450.f;

    /**
     * While |Z error| exceeds this (cm), speed-deficit / tracking demand is attenuated so the policy
     * can climb without being pushed to cruise at the horizontal speed limit first.
     */
    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0"))
    float Phase2SpeedDemandMaxZErrCm = 220.f;

    // --- Phase 4: moving look-at on a stationary movement target ---

    /** Horizontal speed (cm/s) of the synthetic look-at point in empty space. */
    UPROPERTY(EditAnywhere, Category="Training|Phase4", meta=(ClampMin="50"))
    float LookAtMoveSpeedCmSec = 450.f;

    /** Seconds between random retargets of look-at travel direction. */
    UPROPERTY(EditAnywhere, Category="Training|Phase4", meta=(ClampMin="0.25"))
    float LookAtRetargetIntervalSec = 2.5f;

    /** Per-step reward scale while yaw error is inside LookAtTrackingYawWindowDeg. */
    UPROPERTY(EditAnywhere, Category="Training|Phase4", meta=(ClampMin="0"))
    float LookAtTrackingRewardFactor = 0.35f;

    /** Per-step penalty scale while yaw error exceeds the tracking window. */
    UPROPERTY(EditAnywhere, Category="Training|Phase4", meta=(ClampMin="0"))
    float LookAtMisalignPenaltyFactor = 0.12f;

    /** Yaw error (deg) inside which LookAtTrackingReward applies. */
    UPROPERTY(EditAnywhere, Category="Training|Phase4", meta=(ClampMin="5"))
    float LookAtTrackingYawWindowDeg = 25.f;

    /** Minimum seconds between position jackpots at the same stationary target. */
    UPROPERTY(EditAnywhere, Category="Training|Phase4", meta=(ClampMin="0"))
    float PositionJackpotCooldownSec = 10.f;

    UPROPERTY(EditAnywhere, Category="Training")
    float MaxAllowedSpeed = 2000.f;

    /**
     * Minimum speed limit (cm/s) randomly assigned to each training episode.
     * The training manager samples EpisodeSpeedLimit in [MinTrainingSpeedLimit, MaxAllowedSpeed].
     * Set to 0 to disable speed-limit randomization.
     */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="0"))
    float MinTrainingSpeedLimit = 300.f;

    /**
     * Legacy — superseded by OverspeedSoftPenaltyFactor. Unused when SpeedTrapPenaltyFactor is 0.
     */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="0.5", ClampMax="1.5"))
    float SpeedTrapThresholdFraction = 1.05f;

    /** Grace above desired/profile speed before overspeed penalty applies (e.g. 0.01 = 1%). */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="0", ClampMax="0.1"))
    float OverspeedGraceFraction = 0.01f;

    /** Minimum DesiredSpeed as a fraction of active limit (prevents zero profile speed near the goal). */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="0.05", ClampMax="0.5"))
    float MinApproachDesiredSpeedFraction = 0.12f;

    /** Overspeed ratio is clamped to this before squaring (prevents -50/step spikes). */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="0.5"))
    float OverspeedMaxRatio = 1.5f;

    /** Denominator floor for overspeed: max(DesiredSpeedRef, limit * this fraction). */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="0.05", ClampMax="0.5"))
    float OverspeedReferenceMinFraction = 0.20f;

    /** No overspeed penalty when 3D distance to target is within this multiple of success radius. */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="1"))
    float OverspeedDisableNearSuccessRadiusScale = 1.25f;

    /**
     * Scale applied to the extra (non-linear) dist penalty when closing toward target (cm/s).
     * Keeps a mild linear distance cost while avoiding -500 episode totals on SUCCESS.
     */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="0", ClampMax="1"))
    float DistPenaltyScaleWhenProgressing = 0.35f;

    /** Closing speed (cm/s) that counts as "making progress" for dist-penalty relief. */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="0"))
    float DistPenaltyProgressReliefSpeedCmSec = 25.f;

    /** Per-step reward clamp before DeltaTime (prevents hitch / overspeed corruption). */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="1"))
    float MaxPerStepRewardMagnitude = 12.f;

    /**
     * Floor (cm) for approach braking when bScaleBrakingStartWithLookAhead is true.
     * Actual braking distance = max(this, PathLookAhead(speed) + JackpotSuccessRadiusCm) to match
     * BTTask_FollowNavPath / FollowPatrolSpline carrot distances (not a fixed short ramp).
     */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="250"))
    float BrakingStartDistanceCm = 600.f;

    /**
     * When true, BrakingStartDistanceCm is raised per episode to at least the same Pure Pursuit
     * look-ahead distance the BT uses: clamp(SpeedLimit * PathLookAheadTimeHorizon, min, max) + success radius.
     */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum")
    bool bScaleBrakingStartWithLookAhead = true;

    /** Success / acceptance radius (cm); mirrors BT AcceptanceRadius and jackpot sphere. */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="50"))
    float JackpotSuccessRadiusCm = 200.f;

    /** Max speed (cm/s) for jackpot/hover gate; actual threshold = min(this, ActiveLimit * fraction). */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="10"))
    float JackpotSpeedThresholdMaxCm = 250.f;

    /** Scales jackpot/hover speed threshold with commanded limit (e.g. 0.125 → 250 at 2000 cm/s). */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="0.01", ClampMax="1"))
    float JackpotSpeedLimitFraction = 0.125f;

    /**
     * Distance from episode target (cm) below which speed utilization reward fades to zero
     * and effort/tilt penalties return to full strength. Outside this radius = transit phase.
     * Should be larger than the success zone (200cm). Default: 600 cm.
     */
    UPROPERTY(EditAnywhere, Category="Training|Speed Curriculum", meta=(ClampMin="200"))
    float SpeedUtilizationFadeRadius = 800.f;

    /** Max roll or pitch magnitude (deg) before TiltExcessPenalty applies. */
    UPROPERTY(EditAnywhere, Category="Training|Attitude", meta=(ClampMin="5"))
    float MaxAllowedTiltDeg = 35.f;

    /** Roll/pitch below this (deg) incur no tilt-excess penalty (comfort banking). */
    UPROPERTY(EditAnywhere, Category="Training|Attitude", meta=(ClampMin="0"))
    float TiltComfortDeg = 25.f;

    /** Max local roll/pitch angular rate (deg/s) before rate-excess penalty. */
    UPROPERTY(EditAnywhere, Category="Training|Attitude", meta=(ClampMin="10"))
    float MaxRollPitchRateDegPerSec = 90.f;

    /**
     * Scales vReward/facing (not tilt-excess). Use ~90 so normal bank is not zeroed; tilt cap uses MaxAllowedTiltDeg.
     */
    UPROPERTY(EditAnywhere, Category="Training|Attitude", meta=(ClampMin="30"))
    float StabilityMultiplierRefDeg = 90.f;

    /**
     * 0 = no KinematicFreedom attenuation on tilt-rate penalty; 0.8 = legacy transit relief.
     */
    UPROPERTY(EditAnywhere, Category="Training|Attitude", meta=(ClampMin="0", ClampMax="1"))
    float KinematicFreedomTiltAttenuation = 0.8f;

    /** Seconds after reset during which jitter/drift penalties ramp up (tilt penalties are not armored). */
    UPROPERTY(EditAnywhere, Category="Training|Attitude", meta=(ClampMin="0.1"))
    float TakeoffArmorDurationSec = 0.5f;

    /** |delta ZError| that yields full AltitudeProgressFactor per RL step. */
    UPROPERTY(EditAnywhere, Category="Training|Altitude", meta=(ClampMin="10"))
    float AltitudeProgressRefCm = 50.f;

    /** Target must be at least this many cm above drone for ClimbHintFactor. */
    UPROPERTY(EditAnywhere, Category="Training|Altitude", meta=(ClampMin="0"))
    float ClimbHintMinAltitudeErrorCm = 80.f;

    /** stayAloftBonus when |drone.Z - target.Z| <= this and XY within StayAloftXYRangeCm. */
    UPROPERTY(EditAnywhere, Category="Training|Altitude", meta=(ClampMin="50"))
    float StayAloftMaxAltitudeDiffCm = 380.f;

    UPROPERTY(EditAnywhere, Category="Training|Altitude", meta=(ClampMin="100"))
    float StayAloftXYRangeCm = 800.f;

    /** NO_PROGRESS: also counts Z improvement when near in XY and target is above. */
    UPROPERTY(EditAnywhere, Category="Training|Altitude", meta=(ClampMin="5"))
    float ZProgressEpsilonCm = 25.f;

    UPROPERTY(EditAnywhere, Category="Training|Altitude", meta=(ClampMin="50"))
    float ZProgressMaxXYCm = 500.f;

    UPROPERTY(EditAnywhere, Category="Training|Altitude", meta=(ClampMin="0"))
    float ZProgressMinAltitudeErrorCm = 100.f;

    /** Multiplier on AltitudeProgress reward when a thruster started detached. */
    UPROPERTY(EditAnywhere, Category="Training|Altitude", meta=(ClampMin="1"))
    float DetachedAltitudeBoost = 1.25f;

    UPROPERTY(EditAnywhere, Category="Training")
    float LostDistance = 5000.f;

    /**
     * LIVE GAMEPLAY ONLY: BT commander target / look-at / RL pilot integration (see ADroneGameplayManager).
     * ADroneTrainingManager ignores this — targets, look-at, and episode speed limits come from FDroneTrainingState.
     */
    UPROPERTY(EditAnywhere, Category="Training")
    bool bAllowCommanderOverrides = false;

    UPROPERTY(EditAnywhere, Category="Training")
    float ResetSafeTime = 0.8f;

    /** Default calm baseline: 0 disables wind until explicitly enabled for disturbance curriculum. */
    UPROPERTY(EditAnywhere, Category="Training")
    float WindStrength = 0.f;

    UPROPERTY(EditAnywhere, Category="Training")
    float WindGustInterval = 3.f;

    /** Default calm baseline: 0 disables mid-episode thruster failure until baseline hover/position passes. */
    UPROPERTY(EditAnywhere, Category="Training")
    float ThrusterFailureChancePerSecond = 0.0f;

    /** Random “impact punch” event chance per second. When it triggers, the drone receives
     *  damage + physics impulse, either to the body or to a random (non-detached) thruster. */
    UPROPERTY(EditAnywhere, Category="Training|Impacts", meta=(ClampMin="0.0"))
    float ImpactPunchChancePerSecond = 0.0f;

    /** If true event hits: probability the impact targets the drone body (otherwise it targets a thruster). */
    UPROPERTY(EditAnywhere, Category="Training|Impacts", meta=(ClampMin="0.0", ClampMax="1.0"))
    float ImpactPunchBodyHitChance = 0.5f;

    /** Raw body damage range applied on impact punch (server-side). */
    UPROPERTY(EditAnywhere, Category="Training|Impacts", meta=(ClampMin="0.0"))
    float ImpactPunchBodyDamageMin = 10.f;

    UPROPERTY(EditAnywhere, Category="Training|Impacts", meta=(ClampMin="0.0"))
    float ImpactPunchBodyDamageMax = 30.f;

    /** Thruster damage range expressed as normalized fraction of the thruster's MaxHealth. */
    UPROPERTY(EditAnywhere, Category="Training|Impacts", meta=(ClampMin="0.0"))
    float ImpactPunchThrusterDamageNormalizedMin = 0.15f;

    UPROPERTY(EditAnywhere, Category="Training|Impacts", meta=(ClampMin="0.0"))
    float ImpactPunchThrusterDamageNormalizedMax = 0.45f;

    /** Multiplier applied to the impulse direction magnitude (so impulse strength scales). */
    UPROPERTY(EditAnywhere, Category="Training|Impacts", meta=(ClampMin="0.0"))
    float ImpactPunchImpulseStrengthMultiplier = 1.0f;

    /** Chance to start an episode with one operational thruster detached (default 0 for calm baseline). */
    UPROPERTY(EditAnywhere, Category="Training|Failures", meta=(ClampMin="0.0", ClampMax="1.0"))
    float StartWithDetachedThrusterChance = 0.0f;

    /** If true, start-detach can still happen in Phase 1 (position-only). Default false for calm baseline. */
    UPROPERTY(EditAnywhere, Category="Training|Failures")
    bool bAllowStartDetachInPhase1 = false;

    /** Yaw-rate hard guard (deg/s). If exceeded continuously for SpinTerminationDuration, episode truncates. */
    UPROPERTY(EditAnywhere, Category="Training|Safety", meta=(ClampMin="0"))
    float SpinTerminationYawRateDegPerSec = 420.f;

    /** Required sustained time above SpinTerminationYawRateDegPerSec before truncation. */
    UPROPERTY(EditAnywhere, Category="Training|Safety", meta=(ClampMin="0"))
    float SpinTerminationDuration = 0.9f;

    /**
     * While horizontal distance to episode target is at most this (cm), yaw-spin termination
     * does not accumulate — avoids truncating episodes during legitimate alignment near the goal.
     * Set 0 to always enforce spin termination (legacy behavior).
     */
    UPROPERTY(EditAnywhere, Category="Training|Safety", meta=(ClampMin="0"))
    float SpinTerminationSuspendNearTargetRadiusCm = 280.f;

    /** Time the drone can remain inverted (roll/pitch over threshold) before termination. */
    UPROPERTY(EditAnywhere, Category="Training|Safety")
    float FlippedTerminationDuration = 0.3f;

    /** Progress timeout (seconds). If target distance does not improve by ProgressDistanceEpsilonCm, episode truncates. */
    UPROPERTY(EditAnywhere, Category="Training|Safety")
    float NoProgressTimeout = 6.0f;

    /** Minimum improvement (cm) that counts as meaningful progress for no-progress timeout logic. */
    UPROPERTY(EditAnywhere, Category="Training|Safety")
    float ProgressDistanceEpsilonCm = 35.f;

    /** Phase 2+: max |yaw error| (deg) to hold inside success zone toward jackpot / terminate. */
    UPROPERTY(EditAnywhere, Category="Training|Success", meta=(ClampMin="0"))
    float JackpotYawThresholdStrictDeg = 30.f;

    /** Phase 1 companion when yaw gate is evaluated (Phase 1 normally ignores yaw for success). */
    UPROPERTY(EditAnywhere, Category="Training|Success", meta=(ClampMin="0"))
    float JackpotYawThresholdLooseDeg = 35.f;

    /** Seconds to hold distance + speed + yaw inside success zone before jackpot fires. */
    UPROPERTY(EditAnywhere, Category="Training|Success", meta=(ClampMin="0"))
    float JackpotRequiredHoldSeconds = 1.5f;

    /**
     * 0 = use instantaneous yaw error for the jackpot gate.
     * >0 = Lerp toward measured error each tick (reduces hover timer resets from orientation jitter).
     */
    UPROPERTY(EditAnywhere, Category="Training|Success", meta=(ClampMin="0", ClampMax="1"))
    float JackpotYawGateSmoothingAlpha = 0.f;

    /** Outside this radius (cm) from EpisodeTarget, TargetCenteringFactor bonus is zero. Default matches 200 cm success/hover sphere. */
    UPROPERTY(EditAnywhere, Category="Training|Success", meta=(ClampMin="10"))
    float TargetCenteringOuterRadiusCm = 200.f;

    /** Full bullseye: centering scalar is 1 at or inside this radius (cm). Must be less than outer. */
    UPROPERTY(EditAnywhere, Category="Training|Success", meta=(ClampMin="5"))
    float TargetCenteringInnerRadiusCm = 50.f;

    UPROPERTY(EditAnywhere, Category="Training")
    FRewardWeights RewardWeights;

    /** Horizontal extension beyond target used to build persistent yaw setpoints. */
    UPROPERTY(EditAnywhere, Category="Training|Yaw")
    float LookPastTargetDistance = 1400.f;

    UPROPERTY(EditAnywhere, Category="Sensors")
    float SensorRange = 1000.f;

    UPROPERTY(EditAnywhere, Category="Sensors")
    float DroneRadius = 200.f;

    // ---------------------------------------------------------------
    // Physics Profile & Control Contract (v2)
    // ---------------------------------------------------------------

    /** Explicit mesh-independent hull physics & sensor envelope profile. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|PhysicsProfile")
    FDronePhysicsProfile PhysicsProfile;

    /** When true, policy throttle channels [0..3] are residual commands around calibrated hover trim. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Training|ActionContract")
    bool bUseHoverTrimResidualActions = true;

    /** Half-range for residual throttle mapping around hover trim. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Training|ActionContract", meta = (ClampMin = "0.1", ClampMax = "1.0"))
    float ResidualThrottleHalfRange = 0.55f;

    /** When true, thruster max thrust scales with remaining health fraction down to MinDegradedThrustFraction. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Damage")
    bool bScaleMaxThrustWithHealth = true;

    /** Minimum fraction of MaxThrust retained at near-zero health before detachment. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Damage", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float MinDegradedThrustFraction = 0.25f;

    /** Maximum spawn pitch/roll magnitude (deg) for Phase 1 calm baseline calibration. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Training|Baseline", meta = (ClampMin = "0.0", ClampMax = "45.0"))
    float BaselinePhase1MaxSpawnTiltDeg = 5.0f;

    /** When true, enforces calm baseline disturbance settings during Phase 1 runs and logs warnings if overridden. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Training|Baseline")
    bool bEnforceCalmPhase1Baseline = true;

    /** Resets disturbance fields on this Data Asset to the calm baseline preset. */
    UFUNCTION(CallInEditor, Category = "Training|Baseline")
    void ApplyBaselineCalmPreset()
    {
        WindStrength = 0.f;
        ThrusterFailureChancePerSecond = 0.f;
        StartWithDetachedThrusterChance = 0.f;
        bAllowStartDetachInPhase1 = false;
        ImpactPunchChancePerSecond = 0.f;
        BaselinePhase1MaxSpawnTiltDeg = 5.f;
        bEnforceCalmPhase1Baseline = true;
    }

    float GetEffectiveEnvelopeRadiusCm() const
    {
        return FMath::Max(PhysicsProfile.CollisionEnvelopeRadiusCm > 0.f ? PhysicsProfile.CollisionEnvelopeRadiusCm : DroneRadius, 20.f);
    }

    // ---------------------------------------------------------------
    // Phase 5: NavMesh Corridor Training
    // ---------------------------------------------------------------

    /** Minimum hover height (cm) above the floor mesh for Phase 5 waypoints and spawn points.
     *  Prevents generating targets that clip into floor geometry or low ceilings. */
    UPROPERTY(EditAnywhere, Category="Training|Phase5")
    float NavMinHoverHeight = 150.f;

    /** Maximum hover height (cm) above the floor mesh. Randomised per waypoint for vertical variety.
     *  Should be low enough that the drone stays under ceiling geometry in your level. */
    UPROPERTY(EditAnywhere, Category="Training|Phase5")
    float NavMaxHoverHeight = 400.f;

    /** Acceptance radius (cm) at which a NavMesh waypoint is considered physically reached.
     *  Mirrors BTTask_FollowNavPath::AcceptanceRadius (default 200) × 1.25 safety margin. */
    UPROPERTY(EditAnywhere, Category="Training|Phase5")
    float NavWaypointAcceptanceRadius = 250.f;

    /** Seconds before a per-waypoint stuck timeout fires and terminates the episode. */
    UPROPERTY(EditAnywhere, Category="Training|Phase5")
    float NavWaypointTimeout = 20.f;

    /** Flat reward bonus (added to PendingReward) each time a NavMesh waypoint is reached. */
    UPROPERTY(EditAnywhere, Category="Training|Phase5")
    float NavWaypointBonus = 30.f;

    /** Search radius (cm) used when sampling random destination points on the NavMesh.
     *  Must be large enough to generate multi-turn paths in your building layout. */
    UPROPERTY(EditAnywhere, Category="Training|Phase5")
    float NavDestinationRadius = 3000.f;

    /** ObstaclePenaltyFactor override for Phase6_NavMeshCorridor training.
     *  A higher value (2-3×) reinforces wall avoidance during tight corridor navigation.
     *  Does not affect Phases 1-4. */
    UPROPERTY(EditAnywhere, Category="Training|Phase5")
    float Phase5ObstaclePenaltyFactor = 2.5f;

    /** Maximum downward raycast distance (cm) to find the floor below a NavMesh point.
     *  Set to at least the tallest interior space height in your building map. */
    UPROPERTY(EditAnywhere, Category="Training|Phase5")
    float FloorFindRayLength = 3000.f;

    /** Sphere radius (cm) used to overlap-test spawn and waypoint candidates against
     *  WorldStatic geometry. Set to roughly half the drone body diameter. */
    UPROPERTY(EditAnywhere, Category="Training|Phase5")
    float SpawnValidationRadius = 80.f;

    /** Minimum / baseline Pure Pursuit carrot distance (cm) — mirrors BTTask_FollowNavPath::PathLookAheadDistance. */
    UPROPERTY(EditAnywhere, Category="Training|Navigation (Pure Pursuit)")
    float PathLookAheadDistance = 400.f;

    /**
     * Seconds ahead the BT/training carrot is placed: LookAhead = clamp(SpeedLimit * Horizon, min, max).
     * Mirrors BTTask_FollowNavPath::LookAheadTimeHorizon (0.6s → 720 cm at 1200 cm/s).
     */
    UPROPERTY(EditAnywhere, Category="Training|Navigation (Pure Pursuit)", meta=(ClampMin="0.1", ClampMax="3.0"))
    float PathLookAheadTimeHorizon = 0.6f;

    /** Upper cap (cm) on dynamic look-ahead — mirrors BTTask_FollowNavPath::PathLookAheadMaxDistance. */
    UPROPERTY(EditAnywhere, Category="Training|Navigation (Pure Pursuit)")
    float PathLookAheadMaxDistance = 1500.f;

    /** Scalar applied to look-ahead distance when navigating sharp corners (Phase 5 / BT). */
    UPROPERTY(EditAnywhere, Category="Training|Navigation (Pure Pursuit)")
    float CornerLookAheadScalar = 0.5f;

    /** Maximum allowed cross-track error (cm) before the path is immediately rebuilt. */
    UPROPERTY(EditAnywhere, Category="Training|Phase5")
    float MaxCrossTrackError = 300.f;

    /** Interpolation speed (cm/s) no longer drives the target movement directly, but
     *  can still be used as a cap for target advancement if needed. */
    UPROPERTY(EditAnywhere, Category="Training|Phase5")
    float NavInterpolationSpeed = 800.f;
};