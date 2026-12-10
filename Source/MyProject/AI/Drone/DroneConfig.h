#pragma once

#include "CoreMinimal.h"
#include "Engine/DataAsset.h"
#include "DroneControlContract.h"
#include "DroneConfig.generated.h"

/**
 * Reward weights (reward v2). All continuous terms are per-second rates: the trainer multiplies the summed,
 * clamped rate by the RL step interval. Discrete terms (jackpot / penalties) are added once.
 * Typical per-second totals: ~-0.2 loitering away from the goal, ~+1.7 flying well toward it, ~+3 holding at the
 * goal — so arriving sooner is always worth more, and failing (crash / lost) is worse than flying.
 */
USTRUCT(BlueprintType)
struct FRewardWeights
{
    GENERATED_BODY()

    // --- Navigation ---

    /** Reward for matching the desired velocity vector (braking profile toward target + target velocity). [0..1] * factor. */
    UPROPERTY(EditAnywhere, Category="Rewards|Navigation")
    float VelocityTrackingFactor = 1.0f;

    /** Reward for closing speed toward the target, normalized by the active speed ceiling. [-1..1] * factor. */
    UPROPERTY(EditAnywhere, Category="Rewards|Navigation")
    float ProgressFactor = 1.0f;

    /**
     * Per-second cost while outside the success radius. Makes every extra second away from the goal cost reward,
     * so the fastest stable approach is optimal (dense reward would otherwise favour dawdling). Negative.
     */
    UPROPERTY(EditAnywhere, Category="Rewards|Navigation")
    float OutsideGoalTimePenalty = -1.0f;

    /** Distance cost -D/(D + DistanceRefCm) * factor. Bounded, gradient everywhere. */
    UPROPERTY(EditAnywhere, Category="Rewards|Navigation")
    float DistanceFactor = 0.5f;

    /** Distance (cm) at which the distance cost reaches half of DistanceFactor. */
    UPROPERTY(EditAnywhere, Category="Rewards|Navigation", meta=(ClampMin="50"))
    float DistanceRefCm = 1000.f;

    /** Bullseye reward inside JackpotSuccessRadiusCm: (1 - D/R)^2 * factor. */
    UPROPERTY(EditAnywhere, Category="Rewards|Navigation")
    float PrecisionFactor = 1.0f;

    /** Quadratic penalty for exceeding a commanded speed limit (only when a limit is set). Negative. */
    UPROPERTY(EditAnywhere, Category="Rewards|Navigation")
    float OverspeedPenaltyFactor = -2.0f;

    // --- Heading ---

    /** cos(yaw error) * factor; faded out only beyond MaxAllowedTiltDeg (banking to fly fast is not punished). */
    UPROPERTY(EditAnywhere, Category="Rewards|Heading")
    float FacingFactor = 0.5f;

    /** Penalty on (yaw rate - desired heading rate)/180 deg/s, squared. Replaces spin and heading-drift penalties. Negative. */
    UPROPERTY(EditAnywhere, Category="Rewards|Heading")
    float YawRateErrorPenaltyFactor = -0.2f;

    // --- Stability ---

    /** Small per-second bonus while not inverted, so dense costs never make early termination attractive. */
    UPROPERTY(EditAnywhere, Category="Rewards|Stability", meta=(ClampMin="0"))
    float AliveBonus = 0.5f;

    /** Penalty ((tilt - TiltComfortDeg) / (MaxAllowedTiltDeg - TiltComfortDeg))^2, clamped to 4. Negative. */
    UPROPERTY(EditAnywhere, Category="Rewards|Stability")
    float TiltPenaltyFactor = -1.0f;

    /** Penalty (roll/pitch rate / MaxRollPitchRateDegPerSec)^2, clamped to 4. Negative. */
    UPROPERTY(EditAnywhere, Category="Rewards|Stability")
    float AngularRatePenaltyFactor = -0.1f;

    /**
     * Stability reward (uprightness * low roll/pitch rate) during the post-loss recovery window only, faded by the
     * window weight (see UDroneConfig::ThrusterLossRecoveryWindowSec). Not paid for the rest of the episode.
     */
    UPROPERTY(EditAnywhere, Category="Rewards|Stability", meta=(ClampMin="0"))
    float DetachedRecoveryRewardFactor = 0.25f;

    // --- Actuation ---

    /** Penalty on mean |action(t) - action(t-1)| over all 12 channels (throttle + both gimbal axes). Negative. */
    UPROPERTY(EditAnywhere, Category="Rewards|Actuation")
    float ActionRatePenaltyFactor = -0.3f;

    /** Penalty on mean applied throttle^2 (energy). Negative. */
    UPROPERTY(EditAnywhere, Category="Rewards|Actuation")
    float EffortPenaltyFactor = -0.05f;

    // --- Discrete ---

    /** One-shot reward on SUCCESS (hold inside the success zone, slow, facing correctly). */
    UPROPERTY(EditAnywhere, Category="Rewards|Discrete")
    float SuccessJackpotReward = 50.f;

    /** Extra success bonus scaled by remaining episode time: Scale * (1 - TimeInEpisode / MaxEpisodeTime). */
    UPROPERTY(EditAnywhere, Category="Rewards|Discrete", meta=(ClampMin="0"))
    float TimeEfficiencyRewardScale = 20.f;

    /** Out-of-bounds / timeout-style failures (LOST uses 2x, NO_PROGRESS 0.8x). */
    UPROPERTY(EditAnywhere, Category="Rewards|Discrete")
    float BoundsPenalty = -5.f;

    /** Flip termination and per-collision penalty (SPIN_LIMIT uses 0.5x). */
    UPROPERTY(EditAnywhere, Category="Rewards|Discrete")
    float CrashPenalty = -10.f;
};

UCLASS()
class MYPROJECT_API UDroneConfig : public UDataAsset
{
    GENERATED_BODY()

public:
    UPROPERTY(EditAnywhere, Category="Training")
    float MaxEpisodeTime = 60.f;

    UPROPERTY(EditAnywhere, Category="Training")
    float LostDistance = 5000.f;

    UPROPERTY(EditAnywhere, Category="Training")
    FRewardWeights RewardWeights;

    /** Per-step reward-rate clamp before multiplying by the step interval (prevents hitch corruption). */
    UPROPERTY(EditAnywhere, Category="Training", meta=(ClampMin="1"))
    float MaxPerStepRewardMagnitude = 12.f;

    // --- Phase 1 ---

    /**
     * Phase 1 only: per-episode probability of assigning an explicit look-at. Otherwise the look-at is cleared and
     * the heading objective faces the navigation target (holding heading near it).
     */
    UPROPERTY(EditAnywhere, Category="Training|Phase1", meta=(ClampMin="0", ClampMax="1"))
    float Phase1ExplicitLookAtChance = 0.5f;

    /** Maximum spawn pitch/roll magnitude (deg) for Phase 1 calm baseline calibration. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Training|Phase1", meta = (ClampMin = "0.0", ClampMax = "45.0"))
    float BaselinePhase1MaxSpawnTiltDeg = 5.0f;

    /** When true, Phase 1 episodes run without disturbances regardless of the disturbance settings below. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Training|Phase1")
    bool bEnforceCalmPhase1Baseline = true;

    // --- Phase 2 ---

    /** Upper bound (cm/s) when sampling EpisodeSpeedLimit in Phase 2. */
    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0"))
    float Phase2MaxSampledSpeedLimitCm = 800.f;

    /** No-progress termination time (s) in Phase 2. <= 0 uses NoProgressTimeout. */
    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0"))
    float Phase2NoProgressTimeout = 9.0f;

    /** 3D progress epsilon (cm) in Phase 2. <= 0 uses ProgressDistanceEpsilonCm. */
    UPROPERTY(EditAnywhere, Category="Training|Phase2", meta=(ClampMin="0"))
    float Phase2ProgressDistanceEpsilonCm = 28.f;

    // --- Phase 4: moving look-at ---

    /** Horizontal speed (cm/s) of the synthetic moving look-at point. */
    UPROPERTY(EditAnywhere, Category="Training|Phase4", meta=(ClampMin="50"))
    float LookAtMoveSpeedCmSec = 450.f;

    /** Seconds between random changes of look-at travel direction. */
    UPROPERTY(EditAnywhere, Category="Training|Phase4", meta=(ClampMin="0.25"))
    float LookAtRetargetIntervalSec = 2.5f;

    /** Minimum seconds between position jackpots in continuous (non-terminating) episodes. */
    UPROPERTY(EditAnywhere, Category="Training|Phase4", meta=(ClampMin="0"))
    float PositionJackpotCooldownSec = 10.f;

    // --- Moving / re-assigned targets (mirrors BT behaviour) ---

    /** First curriculum phase (1-based) in which moving / re-assigned targets are used. Phase 6 never uses them. */
    UPROPERTY(EditAnywhere, Category="Training|MovingTargets", meta=(ClampMin="1", ClampMax="6"))
    int32 MovingTargetMinPhase = 4;

    /** Per-episode probability that the navigation target moves continuously. */
    UPROPERTY(EditAnywhere, Category="Training|MovingTargets", meta=(ClampMin="0", ClampMax="1"))
    float MovingTargetEpisodeChance = 0.5f;

    /** Maximum target speed (cm/s). Each velocity change samples a speed in [0, max]. */
    UPROPERTY(EditAnywhere, Category="Training|MovingTargets", meta=(ClampMin="0"))
    float MovingTargetMaxSpeedCmSec = 400.f;

    /** Seconds between target velocity changes. */
    UPROPERTY(EditAnywhere, Category="Training|MovingTargets", meta=(ClampMin="0.25"))
    float MovingTargetVelocityChangeIntervalSec = 3.f;

    /** Target acceleration (cm/s^2) toward its new velocity (smooth, like a BT-driven carrot). */
    UPROPERTY(EditAnywhere, Category="Training|MovingTargets", meta=(ClampMin="10"))
    float MovingTargetAccelerationCmSec2 = 300.f;

    /** Per-episode probability that the target is re-assigned (teleported) mid-episode, like a new BT task. */
    UPROPERTY(EditAnywhere, Category="Training|MovingTargets", meta=(ClampMin="0", ClampMax="1"))
    float TargetJumpEpisodeChance = 0.5f;

    UPROPERTY(EditAnywhere, Category="Training|MovingTargets", meta=(ClampMin="0.5"))
    float TargetJumpIntervalMinSec = 4.f;

    UPROPERTY(EditAnywhere, Category="Training|MovingTargets", meta=(ClampMin="0.5"))
    float TargetJumpIntervalMaxSec = 10.f;

    /**
     * Target / look-at velocity estimator (training AND gameplay): a finite-difference speed above this (cm/s)
     * is treated as a teleport / re-assignment and observed as zero velocity.
     */
    UPROPERTY(EditAnywhere, Category="Training|MovingTargets", meta=(ClampMin="100"))
    float TargetJumpSpeedThresholdCmSec = 2500.f;

    // --- Speed ---

    UPROPERTY(EditAnywhere, Category="Training|Speed")
    float MaxAllowedSpeed = 2000.f;

    /** Minimum randomized episode speed limit (cm/s). 0 disables speed-limit randomization. */
    UPROPERTY(EditAnywhere, Category="Training|Speed", meta=(ClampMin="0"))
    float MinTrainingSpeedLimit = 300.f;

    /** Grace above the commanded limit before overspeed penalty applies (0.05 = 5%). */
    UPROPERTY(EditAnywhere, Category="Training|Speed", meta=(ClampMin="0", ClampMax="0.5"))
    float OverspeedGraceFraction = 0.05f;

    /** Overspeed ratio is clamped to this before squaring. */
    UPROPERTY(EditAnywhere, Category="Training|Speed", meta=(ClampMin="0.5"))
    float OverspeedMaxRatio = 1.5f;

    /** Minimum desired approach speed outside the success zone as a fraction of the active limit. */
    UPROPERTY(EditAnywhere, Category="Training|Speed", meta=(ClampMin="0.05", ClampMax="0.5"))
    float MinApproachDesiredSpeedFraction = 0.12f;

    /**
     * Deceleration (cm/s^2) assumed by the desired-speed profile v = sqrt(2 * a * (D - R)), capped at the speed limit.
     * The drone is rewarded for cruising at the limit and braking late at this rate. Level-flight horizontal accel is
     * ~g*tan(tilt): 600 ~ 31 deg bank, 980 ~ 45 deg. Higher = more aggressive approaches.
     */
    UPROPERTY(EditAnywhere, Category="Training|Speed", meta=(ClampMin="100"))
    float BrakingDecelerationCmSec2 = 600.f;

    // --- Success ---

    /** Success / acceptance radius (cm); mirrors BT AcceptanceRadius. Also the precision-reward radius. */
    UPROPERTY(EditAnywhere, Category="Training|Success", meta=(ClampMin="50"))
    float JackpotSuccessRadiusCm = 200.f;

    /** Max speed (cm/s, relative to the target) for the success gate; actual = min(this, ActiveLimit * fraction). */
    UPROPERTY(EditAnywhere, Category="Training|Success", meta=(ClampMin="10"))
    float JackpotSpeedThresholdMaxCm = 150.f;

    UPROPERTY(EditAnywhere, Category="Training|Success", meta=(ClampMin="0.01", ClampMax="1"))
    float JackpotSpeedLimitFraction = 0.125f;

    /** Phase 2+: max |yaw error| (deg) required to count success. */
    UPROPERTY(EditAnywhere, Category="Training|Success", meta=(ClampMin="0"))
    float JackpotYawThresholdStrictDeg = 20.f;

    /** Phase 1 yaw threshold (Phase 1 normally ignores yaw for success). */
    UPROPERTY(EditAnywhere, Category="Training|Success", meta=(ClampMin="0"))
    float JackpotYawThresholdLooseDeg = 35.f;

    /** Seconds to hold distance + speed + yaw inside the success zone. */
    UPROPERTY(EditAnywhere, Category="Training|Success", meta=(ClampMin="0"))
    float JackpotRequiredHoldSeconds = 1.5f;

    /** 0 = instantaneous yaw error for the success gate; >0 = exponential smoothing alpha. */
    UPROPERTY(EditAnywhere, Category="Training|Success", meta=(ClampMin="0", ClampMax="1"))
    float JackpotYawGateSmoothingAlpha = 0.f;

    // --- Attitude ---

    /**
     * Tilt (deg from vertical) at which the tilt penalty reaches 1x TiltPenaltyFactor. Facing reward is not reduced
     * below this tilt. Keep well under the 80 deg flip termination.
     */
    UPROPERTY(EditAnywhere, Category="Training|Attitude", meta=(ClampMin="5", ClampMax="80"))
    float MaxAllowedTiltDeg = 60.f;

    /** Tilt (deg) below which there is no tilt penalty: free banking for acceleration / braking. Must be < MaxAllowedTiltDeg. */
    UPROPERTY(EditAnywhere, Category="Training|Attitude", meta=(ClampMin="0"))
    float TiltComfortDeg = 35.f;

    /** Roll/pitch rate (deg/s) at which the angular-rate penalty reaches 1x factor. */
    UPROPERTY(EditAnywhere, Category="Training|Attitude", meta=(ClampMin="10"))
    float MaxRollPitchRateDegPerSec = 120.f;

    // --- No-progress termination ---

    /** Seconds without meaningful progress before NO_PROGRESS termination. */
    UPROPERTY(EditAnywhere, Category="Training|Safety")
    float NoProgressTimeout = 6.0f;

    /** Minimum improvement (cm) that counts as progress. */
    UPROPERTY(EditAnywhere, Category="Training|Safety")
    float ProgressDistanceEpsilonCm = 35.f;

    /** NO_PROGRESS: Z improvement also counts when near in XY and the target is above. */
    UPROPERTY(EditAnywhere, Category="Training|Safety", meta=(ClampMin="5"))
    float ZProgressEpsilonCm = 25.f;

    UPROPERTY(EditAnywhere, Category="Training|Safety", meta=(ClampMin="50"))
    float ZProgressMaxXYCm = 500.f;

    UPROPERTY(EditAnywhere, Category="Training|Safety", meta=(ClampMin="0"))
    float ZProgressMinAltitudeErrorCm = 100.f;

    /** Yaw-rate hard guard (deg/s). Sustained for SpinTerminationDuration terminates the episode. */
    UPROPERTY(EditAnywhere, Category="Training|Safety", meta=(ClampMin="0"))
    float SpinTerminationYawRateDegPerSec = 420.f;

    UPROPERTY(EditAnywhere, Category="Training|Safety", meta=(ClampMin="0"))
    float SpinTerminationDuration = 0.9f;

    /** Spin termination does not accumulate within this XY distance (cm) of the target. 0 = always enforce. */
    UPROPERTY(EditAnywhere, Category="Training|Safety", meta=(ClampMin="0"))
    float SpinTerminationSuspendNearTargetRadiusCm = 280.f;

    /**
     * Training never destroys drones; lethal events from the pawn's fragility rules (high-speed impact or ground
     * damage after losing a thruster, body HP reaching 0) are recorded instead. When true they end the episode as
     * DIED with CrashPenalty, so the policy learns the same rules gameplay enforces.
     */
    UPROPERTY(EditAnywhere, Category="Training|Safety")
    bool bTerminateOnLethalDroneEvents = true;

    /** Seconds the drone may stay tilted > 80 deg before FLIPPED termination (gives impulse recoveries a chance). */
    UPROPERTY(EditAnywhere, Category="Training|Safety", meta=(ClampMin="0"))
    float FlippedTerminationDuration = 0.75f;

    // --- Disturbances & recovery curriculum ---

    /** First curriculum phase (1-based) in which wind / impacts / thruster failures / recovery spawns are active. */
    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="1", ClampMax="6"))
    int32 DisturbanceMinPhase = 3;

    /** Wind gust acceleration (cm/s^2). Direction re-randomized every WindGustInterval. */
    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0"))
    float WindStrength = 60.f;

    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0.1"))
    float WindGustInterval = 3.f;

    /** Mid-episode thruster detachment chance per second (only while all thrusters are attached). */
    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0"))
    float ThrusterFailureChancePerSecond = 0.005f;

    /** Chance to start an episode with one thruster detached. */
    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0.0", ClampMax="1.0"))
    float StartWithDetachedThrusterChance = 0.1f;

    /** If true, start-detach may also happen in Phase 1 (requires bEnforceCalmPhase1Baseline = false). */
    UPROPERTY(EditAnywhere, Category="Training|Disturbances")
    bool bAllowStartDetachInPhase1 = false;

    /** Random impact-punch chance per second: damage + impulse to the body or a random attached thruster. */
    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0.0"))
    float ImpactPunchChancePerSecond = 0.05f;

    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0.0", ClampMax="1.0"))
    float ImpactPunchBodyHitChance = 0.5f;

    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0.0"))
    float ImpactPunchBodyDamageMin = 10.f;

    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0.0"))
    float ImpactPunchBodyDamageMax = 30.f;

    /** Thruster damage range as a fraction of the thruster's MaxHealth. */
    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0.0"))
    float ImpactPunchThrusterDamageNormalizedMin = 0.15f;

    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0.0"))
    float ImpactPunchThrusterDamageNormalizedMax = 0.45f;

    /**
     * Maximum thrusters that may detach in one training episode (start-detach, random failure and impact punches
     * combined). Further punches still push and damage thrusters but cannot detach another one.
     */
    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0", ClampMax="3"))
    int32 MaxThrusterLossesPerEpisode = 1;

    /**
     * Recovery window (s) after a thruster loss (mid-episode or start-detached). Its weight w decays linearly 1 -> 0
     * over the window: navigation / facing rewards and the action-rate penalty are scaled by (1 - w), the detached
     * recovery reward by w, and NO_PROGRESS / STUCK timers are frozen. After the window the reward is identical to
     * an intact drone's, so hovering in place on 3 thrusters is not rewarded. 0 disables.
     */
    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0", ClampMax="10"))
    float ThrusterLossRecoveryWindowSec = 2.0f;

    /** Multiplier on impact impulse magnitude. */
    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0.0"))
    float ImpactPunchImpulseStrengthMultiplier = 1.0f;

    /** Probability that a (non-calm) episode spawns heavily disturbed for recovery practice. */
    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0", ClampMax="1"))
    float RecoverySpawnChance = 0.25f;

    /** Max spawn tilt (deg) for recovery spawns. Regular non-calm spawns use 15..min(MaxAllowedTiltDeg - 5, 40). */
    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0", ClampMax="85"))
    float RecoverySpawnMaxTiltDeg = 70.f;

    /** Max random spawn angular velocity (deg/s) for recovery spawns. */
    UPROPERTY(EditAnywhere, Category="Training|Disturbances", meta=(ClampMin="0"))
    float RecoverySpawnMaxAngularVelocityDegPerSec = 150.f;

    // --- Domain randomization ---

    /** Hull mass is randomized per episode by +-this fraction (training only; requires bOverrideHullMassProperties). */
    UPROPERTY(EditAnywhere, Category="Training|Randomization", meta=(ClampMin="0", ClampMax="0.5"))
    float MassRandomizationFraction = 0.1f;

    /** Observation noise multiplier (training only). 0 disables. */
    UPROPERTY(EditAnywhere, Category="Training|Randomization", meta=(ClampMin="0", ClampMax="5"))
    float ObservationNoiseScale = 1.0f;

    // --- Yaw / navigation helpers ---

    /** Horizontal extension beyond target used to build persistent yaw setpoints. */
    UPROPERTY(EditAnywhere, Category="Training|Yaw")
    float LookPastTargetDistance = 1400.f;

    /** Fallback clearance radius (cm) when PhysicsProfile.CollisionEnvelopeRadiusCm is unset. */
    UPROPERTY(EditAnywhere, Category="Drone")
    float DroneRadius = 200.f;

    // ---------------------------------------------------------------
    // Physics Profile & Control Contract
    // ---------------------------------------------------------------

    /** Explicit mesh-independent hull physics profile. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|PhysicsProfile")
    FDronePhysicsProfile PhysicsProfile;

    /** When true, policy throttle channels [0..3] are residual commands around calibrated hover trim. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Training|ActionContract")
    bool bUseHoverTrimResidualActions = true;

    /** Half-range for residual throttle mapping around hover trim. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Training|ActionContract", meta = (ClampMin = "0.1", ClampMax = "1.0"))
    float ResidualThrottleHalfRange = 0.55f;

    /**
     * After a thruster loss (or any authority asymmetry), the residual-action baseline becomes per-slot trims that hold
     * level hover with zero roll/pitch torque about the shifted COM, instead of one collective trim. Intact drones are
     * unaffected. Also makes hover feasibility require a torque-balanced solution. Applied by training AND gameplay
     * managers (keep identical in both).
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Training|ActionContract")
    bool bUseMomentBalancedHoverTrim = true;

    /**
     * Applied to every thruster by the training AND gameplay managers (keep identical in both).
     * When false, damage never weakens a thruster; it only stops working once detached (authority obs = 1 or 0).
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Damage")
    bool bScaleMaxThrustWithHealth = false;

    /** Minimum fraction of MaxThrust retained at near-zero health (only when bScaleMaxThrustWithHealth). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Damage", meta = (ClampMin = "0.0", ClampMax = "1.0"))
    float MinDegradedThrustFraction = 0.25f;

    /** Resets disturbance fields on this Data Asset to a calm preset (no wind / failures / impacts / recovery spawns). */
    UFUNCTION(CallInEditor, Category = "Training|Disturbances")
    void ApplyBaselineCalmPreset()
    {
        WindStrength = 0.f;
        ThrusterFailureChancePerSecond = 0.f;
        StartWithDetachedThrusterChance = 0.f;
        bAllowStartDetachInPhase1 = false;
        ImpactPunchChancePerSecond = 0.f;
        RecoverySpawnChance = 0.f;
        BaselinePhase1MaxSpawnTiltDeg = 5.f;
        bEnforceCalmPhase1Baseline = true;
    }

    float GetEffectiveEnvelopeRadiusCm() const
    {
        return FMath::Max(PhysicsProfile.CollisionEnvelopeRadiusCm > 0.f ? PhysicsProfile.CollisionEnvelopeRadiusCm : DroneRadius, 20.f);
    }

    // ---------------------------------------------------------------
    // Phase 6: NavMesh Corridor Training
    // ---------------------------------------------------------------

    /** Minimum hover height (cm) above the floor for NavMesh waypoints and spawn points. */
    UPROPERTY(EditAnywhere, Category="Training|Phase6")
    float NavMinHoverHeight = 150.f;

    /** Maximum hover height (cm) above the floor. Randomised per waypoint. */
    UPROPERTY(EditAnywhere, Category="Training|Phase6")
    float NavMaxHoverHeight = 400.f;

    /** Acceptance radius (cm) at which a NavMesh waypoint counts as reached. */
    UPROPERTY(EditAnywhere, Category="Training|Phase6")
    float NavWaypointAcceptanceRadius = 250.f;

    /** Seconds before a per-waypoint timeout terminates the episode. */
    UPROPERTY(EditAnywhere, Category="Training|Phase6")
    float NavWaypointTimeout = 20.f;

    /** Flat reward each time a NavMesh waypoint is reached. */
    UPROPERTY(EditAnywhere, Category="Training|Phase6")
    float NavWaypointBonus = 10.f;

    /** Search radius (cm) when sampling random NavMesh destinations. */
    UPROPERTY(EditAnywhere, Category="Training|Phase6")
    float NavDestinationRadius = 3000.f;

    /** Max downward raycast (cm) to find the floor below a NavMesh point. */
    UPROPERTY(EditAnywhere, Category="Training|Phase6")
    float FloorFindRayLength = 3000.f;

    /** Sphere radius (cm) for overlap-testing spawn and waypoint candidates. */
    UPROPERTY(EditAnywhere, Category="Training|Phase6")
    float SpawnValidationRadius = 80.f;

    /** Minimum Pure Pursuit carrot distance (cm) — mirrors BTTask_FollowNavPath::PathLookAheadDistance. */
    UPROPERTY(EditAnywhere, Category="Training|Navigation (Pure Pursuit)")
    float PathLookAheadDistance = 400.f;

    /** Seconds ahead the carrot is placed: clamp(SpeedLimit * Horizon, min, max). */
    UPROPERTY(EditAnywhere, Category="Training|Navigation (Pure Pursuit)", meta=(ClampMin="0.1", ClampMax="3.0"))
    float PathLookAheadTimeHorizon = 0.6f;

    /** Upper cap (cm) on dynamic look-ahead. */
    UPROPERTY(EditAnywhere, Category="Training|Navigation (Pure Pursuit)")
    float PathLookAheadMaxDistance = 1500.f;

    /** Scalar applied to look-ahead when navigating sharp corners. */
    UPROPERTY(EditAnywhere, Category="Training|Navigation (Pure Pursuit)")
    float CornerLookAheadScalar = 0.5f;

    /** Maximum cross-track error (cm) before the path is rebuilt. */
    UPROPERTY(EditAnywhere, Category="Training|Phase6")
    float MaxCrossTrackError = 300.f;
};
