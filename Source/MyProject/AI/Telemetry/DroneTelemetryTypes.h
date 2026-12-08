#pragma once

#include "CoreMinimal.h"
#include "MyProject/AI/Drone/DroneControlContract.h"
#include "MyProject/AI/Drone/DroneSensorComponent.h"
#include "DroneTelemetryTypes.generated.h"

UENUM(BlueprintType)
enum class EDroneTelemetryMode : uint8
{
	Calibration,
	Training,
	GameplayInference,
	BehaviorTreeControlled
};

UENUM(BlueprintType)
enum class EDroneSlotOperationalStatus : uint8
{
	Healthy,
	Degraded,
	Detached,
	MissingConfigError
};

USTRUCT(BlueprintType)
struct MYPROJECT_API FDroneThrusterSlotSnapshot
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	EDroneThrusterSlot SlotId = EDroneThrusterSlot::FrontLeft;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FName SlotShortName = TEXT("FL");

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	EDroneSlotOperationalStatus Status = EDroneSlotOperationalStatus::MissingConfigError;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float HealthFraction = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float EffectiveAuthority = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector MountLocalPosCm = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector MountWorldPosCm = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector PivotLocalPosCm = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector ForceApplicationLocalPosCm = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector ForceApplicationWorldPosCm = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector BaseThrustDirLocal = FVector::UpVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector CurrentThrustDirLocal = FVector::UpVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector CurrentThrustDirWorld = FVector::UpVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector GimbalAxisLocal = FVector::ForwardVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector PitchGimbalAxisLocal = FVector::RightVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float CommandedThrottle = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float AppliedThrottle = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float CommandedGimbalAlpha = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float ActualGimbalDeg = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float CommandedPitchGimbalAlpha = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float ActualPitchGimbalDeg = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float MaxThrust = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float AppliedThrust = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector AppliedForceWorld = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector TorqueAboutHullCOM = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bAssemblyAttached = false;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector DebrisWorldPosCm = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector DebrisLocalPosCm = FVector::ZeroVector;
};

USTRUCT(BlueprintType)
struct MYPROJECT_API FDroneTelemetrySnapshot
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	double TimestampSec = 0.0;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int64 FrameNumber = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int64 SampleSequence = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FString DroneName;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int32 AgentId = -1;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	EDroneTelemetryMode Mode = EDroneTelemetryMode::GameplayInference;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FString TrainingPhaseName = TEXT("None");

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int32 EpisodeIndex = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float EpisodeTimeSec = 0.f;

	// --- Kinematics (physics-body authoritative) ---
	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector BodyWorldPosCm = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FRotator BodyWorldRotDeg = FRotator::ZeroRotator;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector BodyLocalVelCmS = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float WorldSpeedCmS = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector BodyLocalAngVelDegS = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector BodyLocalGravityDir = FVector(0.f, 0.f, -1.f);

	// --- Mass & Envelope ---
	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float HullMassKg = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float ConnectedAssembliesMassKg = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float CoupledTotalMassKg = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector HullCOMLocalCm = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float EnvelopeRadiusCm = 200.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector EnvelopeExtentsCm = FVector(120.f, 120.f, 45.f);

	// --- Target & Heading ---
	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector TargetWorldPosCm = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector TargetLocalDir = FVector::ForwardVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float TargetDistanceCm = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float AltitudeZErrorCm = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector DesiredHeadingLocalDir = FVector::ForwardVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float DesiredHeadingErrorDeg = 0.f;

	// --- Sensors ---
	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	TArray<FDroneSensorRaySample> SensorRays;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector ClosestObstacleLocalDir = FVector(1.f, 1.f, 1.f);

	// --- Fixed 4 Thruster Slots ---
	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	TArray<FDroneThrusterSlotSnapshot> Thrusters;

	// --- Policy & Actions ---
	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	TArray<float> RawPolicyActions;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	TArray<float> NormalizedLogicalActions;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	TArray<float> AppliedActuatorCommands;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float HoverTrimThrottle = 0.5f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bHoverFeasible = true;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int32 NonFiniteObsCount = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int32 ClampedObsCount = 0;

	// --- Training & Recovery ---
	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float LastStepReward = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float EpisodeReward = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RollingMeanReward = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RollingSuccessRate = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RewardTargetTerm = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RewardHoverTerm = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RewardSpinTerm = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RewardSensorTerm = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FString LastTerminationReason = TEXT("None");

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FName ActiveDisturbanceType = NAME_None;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float DisturbanceTimestampSec = -1.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int32 DisturbanceSlotIndex = INDEX_NONE;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bRecoveredFromDisturbance = false;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RecoveryDurationSec = -1.f;

	// --- AI / BT State ---
	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FString AIControllerName = TEXT("None");

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bPossessed = false;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bBrainRunning = false;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bBlackboardValid = false;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FString BTTargetActorName = TEXT("None");

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bBTCanSeeTarget = false;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector LastKnownTargetLocation = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector PredictedInvestigateLocation = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector CommanderMoveTarget = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector CommanderLookAtTarget = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bHasCommanderLookAt = false;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float CommanderSpeedLimitCmS = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FString NavRouteStatus = TEXT("Unknown");

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bGameplayManagerReady = false;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bRegisteredForInference = false;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	double LastInferenceAgeSec = -1.0;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bMovementApplyingForces = false;

	// --- Identifiers ---
	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int32 ObsSchemaVersion = DroneSchemaConstants::ObservationSchemaVersion;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int32 ActSchemaVersion = DroneSchemaConstants::ActionSchemaVersion;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FString PhysicsProfileId;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FString VisualMeshAssetName;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FString CheckpointIdentifier;
};

USTRUCT(BlueprintType)
struct MYPROJECT_API FDroneDisturbanceEventRecord
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	double TimestampSec = 0.0;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int32 EpisodeIndex = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FName EventType = NAME_None;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FName SlotShortName = NAME_None;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector AssemblyWorldPosCm = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FVector InheritedPointVelCmS = FVector::ZeroVector;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RecoveryDurationSec = -1.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bRecovered = false;
};

USTRUCT(BlueprintType)
struct MYPROJECT_API FDroneEpisodeSummaryRecord
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	int32 EpisodeIndex = 0;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FString TerminationReason;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float EpisodeReward = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RollingMeanReward = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RollingSuccessRate = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float DurationSec = 0.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	FName DisturbanceType = NAME_None;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	float RecoveryDurationSec = -1.f;

	UPROPERTY(BlueprintReadOnly, Category = "Telemetry")
	bool bRecovered = false;
};

/** Bounded circular buffer for live telemetry snapshots. */
class MYPROJECT_API FDroneTelemetryRingBuffer
{
public:
	explicit FDroneTelemetryRingBuffer(int32 InCapacity = 600);

	void SetCapacity(int32 InCapacity);
	void Push(const FDroneTelemetrySnapshot& Sample);
	void Clear();

	int32 Num() const { return Items.Num(); }
	int32 Capacity() const { return MaxCapacity; }

	/** Copies samples in chronological order (oldest -> newest) within WindowSeconds from newest sample. */
	void GetChronologicalWindow(float WindowSeconds, TArray<FDroneTelemetrySnapshot>& OutSamples) const;
	const FDroneTelemetrySnapshot* GetLatest() const;

private:
	TArray<FDroneTelemetrySnapshot> Items;
	int32 MaxCapacity = 600;
	int32 WriteIndex = 0;
	bool bWrapped = false;
};

/** Single-source-of-truth snapshot builder and CSV/JSON exporter. */
class MYPROJECT_API FDroneTelemetryBuilderAndExporter
{
public:
	static FDroneTelemetrySnapshot CaptureSnapshot(
		const class ADronePawn* Drone,
		double RunStartWorldTimeSec,
		int64 SampleSeq);

	static FString EscapeCsvField(const FString& In);
	static FString BuildFramesCsvHeader();
	static FString FormatSnapshotAsCsvRow(const FDroneTelemetrySnapshot& S);

	static FString BuildEpisodesCsvHeader();
	static FString FormatEpisodeAsCsvRow(const FDroneEpisodeSummaryRecord& Ep);

	static bool WriteMetadataJson(
		const FString& OutputDir,
		const FString& RunId,
		const FDroneTelemetrySnapshot& InitialSample,
		float SampleRateHz);

	static bool WriteEventsJson(
		const FString& OutputDir,
		const TArray<FDroneDisturbanceEventRecord>& Events);
};
