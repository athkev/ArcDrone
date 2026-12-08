#pragma once

#include "CoreMinimal.h"
#include "LearningAgentsTrainingEnvironment.h"
#include "DronePolicyEpisodeState.h"
#include "MyProject/AI/Drone/DroneControlContract.h"
#include "DroneTrainingManager.generated.h"

class UDroneConfig;
class ADronePawn;
class ADronePilotAgent;
class ADroneObstacleSpawner;

/** Concrete training environment class needed as ULearningAgentsTrainingEnvironment is Abstract */
UCLASS()
class MYPROJECT_API UDroneTrainingEnvironment : public ULearningAgentsTrainingEnvironment
{
	GENERATED_BODY()
public:
	virtual void GatherAgentReward_Implementation(float& OutReward, const int32 AgentId) override;
	virtual void GatherAgentCompletion_Implementation(ELearningAgentsCompletion& OutCompletion, const int32 AgentId) override;
	virtual void ResetAgentEpisode_Implementation(const int32 AgentId) override;
};

/**
 * Enum to define the reason an episode terminated for better logging and reward handling.
 */
UENUM(BlueprintType)
enum class ETrainingTerminationReason : uint8
{
	NotTerminated,
	Success,
	Crashed,
	Flipped,
	OutOfBounds,
	Timeout
};

/**
 * Enum defining the current level of complexity for the learning agent
 */
UENUM(BlueprintType)
enum class EDroneTrainingPhase : uint8
{
	Phase1_PositionOnly       UMETA(DisplayName = "Phase 1: Position Only"),
	Phase2_FixedYaw           UMETA(DisplayName = "Phase 2: Fixed Yaw"),
	Phase3_FullDecoupling          UMETA(DisplayName = "Phase 3: Full Decoupling"),
	Phase4_MovingLookAtTracking    UMETA(DisplayName = "Phase 4: Moving Look-At Tracking"),
	Phase5_ContinuousPatrol        UMETA(DisplayName = "Phase 5: Continuous Patrol"),
	Phase6_NavMeshCorridor         UMETA(DisplayName = "Phase 6: NavMesh Corridor")
};

USTRUCT(BlueprintType)
struct FDroneTrainingState
{
	GENERATED_BODY()

	UPROPERTY(Transient)
	class ADronePawn* Drone = nullptr;

	UPROPERTY(Transient)
	int32 AgentId = -1;

	FVector SpawnLocation;
	FVector EpisodeTarget;
	float EpisodeReward = 0.f;
	float LastStepReward = 0.f;
	float PendingReward = 0.f;
	float TimeInEpisode = 0.f;
	float TimeSinceReset = 0.f;
	float TimeInTargetRadius = 0.f;
	float TimeSinceLastWaypoint = 0.f;
	/** Accumulates time spent moving slower than StuckSpeedThreshold while far from target.
	 *  Resets when the drone moves fast enough or enters the target zone. */
	float TimeAtLowSpeed = 0.f;
	/** Accumulates time spent flipped (roll/pitch > 80°). Episode terminates after
	 *  DroneConfig::FlippedTerminationDuration. */
	float TimeFlipped = 0.f;
	float TimeHighYawSpin = 0.f;
	float TimeWithoutProgress = 0.f;
	float BestDistanceToTarget = BIG_NUMBER;
	float PreviousDistanceToTarget = -1.f;
	bool bRecentlyReset = true;
	bool bCrashed = false;
	bool bTerminatedThisTick = false;
	ELearningAgentsCompletion CurrentCompletion = ELearningAgentsCompletion::Running;
	FVector EpisodeLookAtTarget;
	bool bUseEpisodeLookAt = false;
	FString LastResetReason = "None";

	TArray<float> PreviousAction;
	TArray<float> CurrentAction;
	TArray<float> RawPolicyAction;
	TArray<float> AppliedActuatorAction;
	TArray<float> LatestObservation;
	int32 LastNonFiniteObsCount = 0;
	int32 LastClampedObsCount = 0;
	int32 LastNonFiniteActCount = 0;
	int32 LastClampedActCount = 0;
	FVector PreviousVelocity = FVector::ZeroVector;
	FString LastCompletedEpisodeReason = TEXT("None");
	float LastCompletedEpisodeReward = 0.f;
	float LastCompletedEpisodeDurationSec = 0.f;

	// --- Explicit Disturbance & Recovery Metrics ---
	FName ActiveDisturbanceType = NAME_None; // Impulse, HealthDegradation, ThrusterDetach, Collision
	float DisturbanceTimestampSec = -1.f;
	int32 DisturbanceSlotIndex = INDEX_NONE;
	float TimeInStableRecoveryEnvelopeSec = 0.f;
	float RecoveryDurationSec = -1.f;
	bool bDisturbanceActive = false;
	bool bRecoveredFromDisturbance = false;
	bool bHoverFeasibleAfterFailure = true;
	float LastProgressPerSec = 0.f;
	float LastYawRateDegPerSec = 0.f;
	float LastTargetTerm = 0.f;
	float LastHoverTerm = 0.f;
	float LastSpinTerm = 0.f;
	float LastSensorTerm = 0.f;
	float LastTiltDeg = 0.f;
	float LastYawErrorDeg = 0.f;
	float LastActionEffort = 0.f;
	float LastActionDelta = 0.f;
	float LastRecoverySignal = 0.f;
	float LastOrientationJitter = 0.f;
	/** Cached speed deficit penalty for telemetry (per-step, before DeltaTime). */
	float LastSpeedDeficitPenalty = 0.f;
	float LastOverspeedPenalty = 0.f;
	float LastSpeedTrackingReward = 0.f;
	float LastTiltExcessPenalty = 0.f;
	float LastAltitudeProgressReward = 0.f;
	float PreviousAbsZErrorCm = -1.f;
	float BestAbsZErrorCm = -1.f;
	float LastAbsZErrorCm = 0.f;
	float LastXYDistToTargetCm = 0.f;
	float Last3DDistToTargetCm = 0.f;
	bool bEpisodeStartedWithDetach = false;

	float PreviousSinPitch = 0.f;
	float PreviousSinRoll = 0.f;

	/** Previous yaw in degrees for shortest-path delta yaw calculations. */
	float PreviousYawDeg = 0.f;

	/** Last computed heading drift penalty magnitude (for telemetry). */
	float LastHeadingDriftPenalty = 0.f;

	/** Smoothed yaw error for jackpot gate; -1 = not initialized this approach. */
	float SmoothedJackpotYawErrorDeg = -1.f;

	/** Speed limit assigned for this episode (cm/s). Set randomly in ResetAgent so
	 *  the NN sees varied speed-limit observations during training and learns to obey them.
	 *  0 = no limit (full-speed episode). */
	float EpisodeSpeedLimit = 0.f;

	// --- Phase 4: moving look-at (stationary movement target) ---
	FVector EpisodeLookAtVelocity = FVector::ZeroVector;
	float TimeUntilLookAtRetarget = 0.f;
	float TimeSinceLastPositionJackpot = 0.f;
	float LastLookAtTrackingTerm = 0.f;

	// --- Phase 6: NavMesh Corridor Waypoint State ---
	/** Full elevated path from spawn to destination, generated once per episode (or re-generated per-leg). */
	TArray<FVector> NavWaypoints;
	/** Index of the waypoint we are currently flying toward. */
	int32 CurrentNavWaypointIndex = 0;
	/** Time accumulated since the last waypoint was reached — episode ends if > NavWaypointTimeout. */
	float TimeSinceNavWaypoint = 0.f;
	/** Current interpolated commanded target position (mirrors BTTask_FollowNavPath InterpolatedTargetLocation). */
	FVector NavInterpolatedTarget = FVector::ZeroVector;
	/** True once NavInterpolatedTarget has been initialised for this episode. */
	bool bNavHasInterpolatedTarget = false;

	FDroneTrainingState()
	{
		PreviousAction = FDroneControlContract::GetNeutralPreviousActionArray(0.5f, true);
		CurrentAction = PreviousAction;
		RawPolicyAction = PreviousAction;
		AppliedActuatorAction = FDroneControlContract::GetNeutralAppliedActionArray(0.5f);
		LatestObservation.Init(0.f, DroneSchemaConstants::ObservationDim);
	}
};

/** Shared global reference for the Environment callbacks since we have exactly 1 training manager active. */
extern class ADroneTrainingManager* GDroneTrainingManager;

UCLASS()
class MYPROJECT_API ADroneTrainingManager : public AActor, public IDronePolicyEpisodeState
{
	GENERATED_BODY()

public:
	ADroneTrainingManager();
	inline bool IsTraining() const { return bIsTraining; }

	// IDronePolicyEpisodeState
	virtual const TArray<float>& GetPreviousActionForObs(int32 AgentId) const override { return GetPreviousAction(AgentId); }
	virtual FVector GetPreviousVelocityForObs(int32 AgentId) const override { return GetPreviousVelocity(AgentId); }
	virtual float GetObservationDeltaTimeForObs() const override { return RLStepInterval; }
	virtual void StoreAgentActionForObs(int32 AgentId, const TArray<float>& Action) override { StoreAgentAction(AgentId, Action); }
	virtual void StoreAgentActionTelemetry(
		int32 AgentId,
		const TArray<float>& RawActions,
		const TArray<float>& LogicalCommands,
		const TArray<float>& AppliedActuators,
		int32 NonFiniteCount,
		int32 ClampedCount) override;
	virtual void StoreAgentObservationTelemetry(
		int32 AgentId,
		const TArray<float>& Observation,
		int32 NonFiniteCount,
		int32 ClampedCount) override;
	virtual bool GetTrainingNavigationForObs(int32 AgentId, FVector& OutTargetWorld, FVector& OutLookAtWorld,
		bool& bOutExplicitLookAt, float& OutEpisodeSpeedLimitCmSec) const override;
	virtual float GetMaxAllowedSpeedForObs() const override;
	virtual bool UseHoverTrimResidualActionsForControl() const override;
	virtual float GetResidualThrottleHalfRangeForControl() const override;

	/** Telemetry & Portfolio Read Accessors */
	const TArray<FDroneTrainingState>& GetActiveDroneStates() const { return ActiveDrones; }
	const FDroneTrainingState* FindTrainingStateForDrone(const ADronePawn* Drone) const;
	const UDroneConfig* GetDroneConfig() const { return DroneConfig; }
	EDroneTrainingPhase GetCurrentTrainingPhase() const { return CurrentTrainingPhase; }
	int32 GetTotalCompletedEpisodes() const { return TotalCompletedEpisodes; }
	float GetRollingMeanEpisodeReward() const;
	float GetRollingSuccessRate() const;
	FString GetActiveCheckpointDirectory() const { return ActiveCheckpointDirectory; }
	FString GetCheckpointStatusMessage() const { return CheckpointStatusMessage; }

	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
	virtual void Tick(float DeltaTime) override;

protected:
	/** Configuration Data Asset for all drone parameters, including rewards. */
	UPROPERTY(EditAnywhere, Category = "Config")
	TObjectPtr<UDroneConfig> DroneConfig;

	UPROPERTY(EditAnywhere, Category = "Training")
	TSubclassOf<ADronePawn> DroneClass;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Learning Agents")
	class ULearningAgentsManager* AgentsManager;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Learning Agents")
	class UDroneInteractor* Interactor;

	UPROPERTY(VisibleAnywhere, BlueprintReadWrite, Category = "Learning Agents")
	class ULearningAgentsPolicy* Policy;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Learning Agents|Training")
	class ULearningAgentsTrainingEnvironment* TrainingEnvironment;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Learning Agents|Training")
	class ULearningAgentsCritic* Critic;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Learning Agents|Training")
	class ULearningAgentsPPOTrainer* PPOTrainer;

	/** Assign your trained (or untrained) Neural Network Asset here in the Editor */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Learning Agents")
	class ULearningAgentsNeuralNetwork* NeuralNetAsset;

	/** Assign your trained Critic Asset here in the Editor to prevent Catastrophic Forgetting */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Learning Agents")
	class ULearningAgentsNeuralNetwork* CriticNeuralNetAsset;

	/** If true, the environment will run the PPO Training loop and overwrite the neural net asset periodically. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Training")
	bool bIsTraining = false;

	/** If true, optimizes the learning agent trainer to use the GPU instead of CPU. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Training|Performance")
	bool bUseGPUTraining = false;

	UPROPERTY(EditAnywhere, Category = "Training|MultiAgent")
	int32 NumAgentsX = 10;

	UPROPERTY(EditAnywhere, Category = "Training|MultiAgent")
	int32 NumAgentsY = 10;

	UPROPERTY(EditAnywhere, Category = "Training|MultiAgent")
	float AgentSpacing = 0.f;

	UPROPERTY(EditAnywhere, Category = "Training")
	float SpawnHeight = 400.f;

	UPROPERTY(EditAnywhere, Category = "Training")
	float MaxTargetRadius = 1500.f;

	UPROPERTY(EditAnywhere, Category = "Training")
	float MinTargetRadius = 500.f;

	/** Optional: drag a DroneObstacleSpawner actor here to auto-regenerate
	 *  obstacle layouts every N completed episodes during training. */
	UPROPERTY(EditAnywhere, Category = "Training|Obstacles")
	ADroneObstacleSpawner* ObstacleSpawner = nullptr;

	/** How many total completed episodes between each obstacle re-randomisation.
	 *  Set to 0 to disable. Recommended: 50–150. */
	UPROPERTY(EditAnywhere, Category = "Training|Obstacles", meta = (ClampMin = "0"))
	int32 EpisodesPerObstacleRespawn = 100;

	/** Controls the current difficulty and logic for generating the Look-At target. Defaults to Phase 1 calm baseline. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Training Curriculum")
	EDroneTrainingPhase CurrentTrainingPhase = EDroneTrainingPhase::Phase1_PositionOnly;

	/**
	 * Step A deterministic physics & actuator calibration mode (disables PPO and cycles individual motors,
	 * collective hover trim, +/- gimbal symmetry, and visual gimbal isolation checks).
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Training|Baseline")
	bool bRunDeterministicActuatorCalibration = false;

	/** Refuse incompatible checkpoints by default; enable only when intentionally forcing an override. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Training|Checkpoints")
	bool bAllowIncompatibleCheckpointLoad = false;

public:
	/** Internal handler to cleanly manage an agent's Reset */
	void ResetAgent(int32 AgentId, FString Reason = "Initial");

	void StoreAgentAction(int32 AgentId, const TArray<float>& Action);
	
	const TArray<float>& GetPreviousAction(int32 AgentId) const;
	FVector GetPreviousVelocity(int32 AgentId) const;

	float GetLastStepReward(int32 AgentId) const;
	ELearningAgentsCompletion GetCurrentCompletion(int32 AgentId) const;

	void ComputeReward(float RLDeltaTime);

	UFUNCTION()
	void SavePolicyToAsset();

	/** Click this button in the Editor Details panel to cleanly park background python and save! */
	UFUNCTION(CallInEditor, Category = "Training|Control")
	void GracefullyStopTraining();

private:
	/** Transient sandbox networks to prevent Shared Memory teardown corruption */
	UPROPERTY(Transient)
	class ULearningAgentsNeuralNetwork* TransientPolicyNet = nullptr;

	UPROPERTY(Transient)
	class ULearningAgentsNeuralNetwork* TransientCriticNet = nullptr;

	UPROPERTY(Transient)
	TArray<FDroneTrainingState> ActiveDrones;

	FTimerHandle SaveTimerHandle;

	// Environment
	float WindTimer = 0.f;
	FVector CurrentWindDirection = FVector::ZeroVector;

	UPROPERTY(EditAnywhere, Category = "Training|Debug")
	bool bDrawDebugTarget = true;

	UPROPERTY(EditAnywhere, Category = "Training|Debug")
	bool bDrawDebugLookAt = true;

	UPROPERTY(EditAnywhere, Category = "Training|Debug")
	bool bDrawDebugSpawn = true;

	UPROPERTY(EditAnywhere, Category = "Training|Debug")
	bool bDrawAllDebugTargets = false;

	UPROPERTY(EditAnywhere, Category = "Training|Debug")
	bool bDrawThrusterForces = false;

	UPROPERTY(EditAnywhere, Category = "Training|Debug")
	bool bDrawSensorLines = false;

	UPROPERTY(EditAnywhere, Category = "Training|Debug")
	bool bDrawNavWaypoints = false;

	UPROPERTY(EditAnywhere, Category = "Training|Debug")
	bool bDrawDebugDroneRadius = false;

	UPROPERTY(EditAnywhere, Category = "Training|Physics")
	float RLStepInterval = 0.05f; // 20 Hz fixed decision making, perfectly independent of GPU/CPU framerates!

	float RLStepTimer = 0.f;

	float TotalAccumulatedReward = 0.f;
	int32 TotalCompletedEpisodes = 0;
	float TelemetryPrintTimer = 0.f;

	UPROPERTY(EditAnywhere, Category = "Training|Debug")
	bool bLogRewardComponents = false;

	// --- OBSTACLE RESPAWN SYNCHRONISATION ---
	// Blocks pillars from teleporting while drones are still mid-flight.
	// When the modulo fires: set flag + record count. Force-truncate remaining agents
	// in Tick. Each ResetAgent decrements the counter. Respawn only when counter == 0.
	bool  bPendingObstacleRespawn      = false;
	int32 DronesResetAfterRespawnPending = 0;
	int32 TotalDronesAtRespawnTrigger    = 0;

	// --- Phase 6 helpers ---
	/**
	 * Builds a validated, floor-elevated NavMesh path from StartLoc.
	 * Each point is placed at FloorHitZ + RandRange(NavMinHoverHeight, NavMaxHoverHeight).
	 * Points that overlap WorldStatic geometry after elevation are silently skipped.
	 * Partial paths (bridging disconnected NavMesh islands) are accepted so the drone
	 * can learn to fly over gaps between elevated platforms and ground-level areas.
	 * Returns empty array on failure.
	 */
	TArray<FVector> FindValidNavWaypoints(const FVector& StartLoc);

	/**
	 * Returns a spawn position for Phase 5 that is:
	 *   • On (or projectable to) the NavMesh.
	 *   • Above the floor by [NavMinHoverHeight, NavMaxHoverHeight].
	 *   • Not inside any WorldStatic mesh (sphere overlap check).
	 * Falls back to CellCenter as-is if validation fails.
	 */
	FVector FindValidSpawnLocation(const FVector& CellCenter);

	/**
	 * Pure Pursuit static helper. Project 'PawnLocation' onto a sequence of path segments (Points),
	 * then advances exactly 'LookAheadDistance' along the path to find the "Carrot".
	 * Calculates optimal targets that adapt perfectly to the drone's speed and position, preventing
	 * runaway targets that drag the drone through walls.
	 */
	static FVector CalculatePurePursuitTarget(const TArray<FVector>& Points, const FVector& PawnLocation, float LookAheadDistance, float CornerLookAheadScalar = 1.0f, float* OutCrossTrackErrorSq = nullptr);

	void UpdatePhase4LookAt(FDroneTrainingState& State, float DeltaTime);
	void LogEffectiveStartupConfiguration(const ADronePawn* SampleDrone) const;
	void StepDeterministicActuatorCalibration(float DeltaTime);
	void UpdateDisturbanceRecoveryMetrics(FDroneTrainingState& State, float DeltaTime);
	FString ResolveCheckpointDirectory() const;
	FString GetPhaseDisplayName(EDroneTrainingPhase Phase) const;

	FString ActiveCheckpointDirectory;
	FString CheckpointStatusMessage = TEXT("Not initialized");
	float CalibrationElapsedSec = 0.f;
	int32 LastCalibrationStage = -1;

	static constexpr int32 RollingWindowCapacity = 100;
	TArray<float> RollingEpisodeRewards;
	TArray<uint8> RollingEpisodeSuccesses;
};