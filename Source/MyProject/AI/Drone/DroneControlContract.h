#pragma once

#include "CoreMinimal.h"
#include "DroneControlContract.generated.h"

/**
 * Stable physical thruster slot identifier.
 * Action channels [0..3] (throttle) and [4..7] (gimbal), plus observation channels,
 * always map in the fixed order FrontLeft(0), FrontRight(1), BackLeft(2), BackRight(3).
 */
UENUM(BlueprintType)
enum class EDroneThrusterSlot : uint8
{
	FrontLeft  = 0 UMETA(DisplayName = "FL (Front Left)"),
	FrontRight = 1 UMETA(DisplayName = "FR (Front Right)"),
	BackLeft   = 2 UMETA(DisplayName = "BL (Back Left)"),
	BackRight  = 3 UMETA(DisplayName = "BR (Back Right)"),
	Auto       = 4 UMETA(DisplayName = "Auto (Resolve From Component Name)")
};

/**
 * Explicit, mesh-independent physics and sensor envelope calibration for a drone profile.
 * Prevents swapping the visible static mesh from silently changing mass, COM, inertia, or sensor scale.
 */
USTRUCT(BlueprintType)
struct MYPROJECT_API FDronePhysicsProfile
{
	GENERATED_BODY()

	/** Stable identifier recorded in checkpoint metadata and telemetry exports. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|PhysicsProfile")
	FName ProfileId = TEXT("ArcDrone_StandardQuad_v1");

	/** When true, enforces HullMassKg, CenterOfMassOffsetCm, and InertiaTensorScale on MeshComp at BeginPlay. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|PhysicsProfile")
	bool bOverrideHullMassProperties = true;

	/** Authoritative mass (kg) of the hull MeshComp physics body (excludes constrained thruster assemblies). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|PhysicsProfile", meta = (ClampMin = "0.1"))
	float HullMassKg = 4.0f;

	/** Explicit Center of Mass nudge (cm) in MeshComp local space. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|PhysicsProfile")
	FVector CenterOfMassOffsetCm = FVector::ZeroVector;

	/** Explicit inertia tensor scale multiplier on MeshComp BodyInstance. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|PhysicsProfile")
	FVector InertiaTensorScale = FVector::OneVector;

	/** Linear damping applied to MeshComp. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|PhysicsProfile", meta = (ClampMin = "0.0"))
	float LinearDamping = 0.05f;

	/** Angular damping applied to MeshComp. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|PhysicsProfile", meta = (ClampMin = "0.0"))
	float AngularDamping = 0.1f;

	/** Authoritative spherical clearance radius (cm) used for sensor normalization and BT nav sweeps. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|PhysicsProfile", meta = (ClampMin = "20.0"))
	float CollisionEnvelopeRadiusCm = 200.f;

	/** Authoritative half-extents (cm) in body-local space for schematic rendering and directional clearance. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|PhysicsProfile")
	FVector CollisionEnvelopeExtentsCm = FVector(120.f, 120.f, 45.f);

	/** When true, sensor normalization uses directional ellipsoid clearance derived from CollisionEnvelopeExtentsCm instead of scalar CollisionEnvelopeRadiusCm. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|PhysicsProfile")
	bool bUseDirectionalSensorEnvelope = false;
};

/**
 * Per-channel raw policy output diagnostics (recorded before clamping or residual mapping).
 */
struct MYPROJECT_API FDroneActionChannelStats
{
	float Min = BIG_NUMBER;
	float Max = -BIG_NUMBER;
	double Sum = 0.0;
	int64 SampleCount = 0;
	int64 ClampedCount = 0;
	int64 NonFiniteCount = 0;

	void Record(float RawVal, bool bWasClamped, bool bWasNonFinite);
	void Reset();
	float GetMean() const { return SampleCount > 0 ? static_cast<float>(Sum / static_cast<double>(SampleCount)) : 0.f; }
};

struct MYPROJECT_API FDroneActionConversionResult
{
	TArray<float> RawActions;
	TArray<float> NormalizedLogicalCommands;
	TArray<float> Throttles;
	TArray<float> Gimbals;       // Axis 1: Yaw/Lateral gimbal [-1, 1]
	TArray<float> PitchGimbals;  // Axis 2: Pitch gimbal [-1, 1]
	int32 NonFiniteCount = 0;
	int32 ClampedCount = 0;
	bool bUsedHoverTrimResidual = true;
	float HoverTrimUsed = 0.5f;
};

namespace DroneSchemaConstants
{
	static constexpr int32 ObservationSchemaVersion = 3;
	static constexpr int32 ActionSchemaVersion = 3;
	static constexpr int32 NumThrusterSlots = 4;
	static constexpr int32 NumActions = 12; // 4 Throttles + 4 YawGimbals + 4 PitchGimbals
	static constexpr int32 ActionDim = NumActions;
	static constexpr int32 ObservationDim = 55;
	static constexpr float DefaultGravityCmS2 = 980.f;

	// Observation offsets (55 floats total, Schema v3)
	static constexpr int32 ObsIdx_TargetDirLocal = 0;        // 3 floats [0..2]
	static constexpr int32 ObsIdx_TargetProximity = 3;       // 1 float  [3]
	static constexpr int32 ObsIdx_WorldZError = 4;           // 1 float  [4]
	static constexpr int32 ObsIdx_LocalGravity = 5;          // 3 floats [5..7]
	static constexpr int32 ObsIdx_LocalVelocity = 8;         // 3 floats [8..10]
	static constexpr int32 ObsIdx_WorldZVelocity = 11;       // 1 float  [11]
	static constexpr int32 ObsIdx_LocalAngVelXYZ = 12;       // 3 floats [12..14] (roll, pitch, yaw deg/s / 100)
	static constexpr int32 ObsIdx_ThrusterAuthority = 15;    // 4 floats [15..18] (0=detached/dead, (0..1]=health authority)
	static constexpr int32 ObsIdx_CurrentThrottles = 19;     // 4 floats [19..22]
	static constexpr int32 ObsIdx_CurrentGimbals = 23;       // 4 floats [23..26] (Yaw axis)
	static constexpr int32 ObsIdx_CurrentPitchGimbals = 27;  // 4 floats [27..30] (Pitch axis)
	static constexpr int32 ObsIdx_ClosestObstacleLocal = 31; // 3 floats [31..33]
	static constexpr int32 ObsIdx_DesiredHeadingLocal = 34;  // 3 floats [34..36]
	static constexpr int32 ObsIdx_HasLookAtFlag = 37;        // 1 float  [37]
	static constexpr int32 ObsIdx_LocalAcceleration = 38;    // 3 floats [38..40]
	static constexpr int32 ObsIdx_PreviousAction = 41;       // 12 floats [41..52]
	static constexpr int32 ObsIdx_NormalizedSpeedLimit = 53; // 1 float  [53]
	static constexpr int32 ObsIdx_SpeedOverBudget = 54;      // 1 float  [54]

	MYPROJECT_API const TArray<FString>& GetObservationLabels();
	MYPROJECT_API const TArray<FString>& GetActionLabels();
	MYPROJECT_API FString GetActionContractName(bool bUseHoverTrimResidual);
}

class MYPROJECT_API FDroneControlContract
{
public:
	static int32 SlotToIndex(EDroneThrusterSlot Slot);
	static EDroneThrusterSlot IndexToSlot(int32 Index);
	static FName SlotToShortName(EDroneThrusterSlot Slot);
	static FString SlotToDisplayLabel(EDroneThrusterSlot Slot);
	static EDroneThrusterSlot InferSlotFromComponentName(const FString& CompName);

	/**
	 * Computes collective hover trim [0.05..0.95] from coupled system mass (kg), gravity (cm/s^2),
	 * and total vertical max thrust (UE force units = kg*cm/s^2).
	 */
	static float ComputeHoverTrimThrottle(
		float TotalSystemMassKg,
		float GravityAccelCmS2,
		float TotalOperationalVerticalMaxThrust,
		bool* bOutHoverFeasible = nullptr);

	/**
	 * Converts 8 raw policy outputs (Gaussian-sampled around 0 in Learning Agents) into
	 * bounded logical commands and per-thruster throttle/gimbal arrays.
	 */
	static FDroneActionConversionResult ConvertRawPolicyAction(
		const TArray<float>& RawPolicyOutputs,
		float HoverTrimThrottle,
		bool bUseHoverTrimResidual = true,
		float ResidualHalfRange = 0.55f);

	/**
	 * Returns the canonical neutral action array stored in PreviousAction/CurrentAction at reset.
	 * In residual mode, raw neutral is 0 across all 8 channels (throttle delta = 0 -> hover trim, gimbal = 0).
	 * In direct mode, throttles = HoverTrimThrottle and gimbals = 0.
	 */
	static TArray<float> GetNeutralPreviousActionArray(float HoverTrimThrottle, bool bUseHoverTrimResidual = true);

	/**
	 * Returns the canonical neutral physical actuator array ([0..3]=HoverTrim, [4..7]=0).
	 */
	static TArray<float> GetNeutralAppliedActionArray(float HoverTrimThrottle);
};
