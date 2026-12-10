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

	/** Authoritative spherical clearance radius (cm) used for BT nav sweeps. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|PhysicsProfile", meta = (ClampMin = "20.0"))
	float CollisionEnvelopeRadiusCm = 200.f;

	/** Authoritative half-extents (cm) in body-local space for schematic rendering and impact-punch placement. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|PhysicsProfile")
	FVector CollisionEnvelopeExtentsCm = FVector(120.f, 120.f, 45.f);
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
	/** Mean of the per-slot trims actually used (equals the collective trim when all slots share it). */
	float HoverTrimUsed = 0.5f;
	/** Per-slot trims actually used, fixed slot order. */
	TArray<float> PerSlotHoverTrimsUsed;
};

namespace DroneSchemaConstants
{
	// v4: removed obstacle-sensor obs, heading as signed sin/cos error, added heading rate + target velocity,
	//     soft (non-saturating) distance encodings. Bumping the version makes v3 checkpoints refuse to load.
	static constexpr int32 ObservationSchemaVersion = 4;
	static constexpr int32 ActionSchemaVersion = 3;
	static constexpr int32 NumThrusterSlots = 4;
	static constexpr int32 NumActions = 12; // 4 Throttles + 4 YawGimbals + 4 PitchGimbals
	static constexpr int32 ActionDim = NumActions;
	static constexpr int32 ObservationDim = 55;
	static constexpr float DefaultGravityCmS2 = 980.f;

	/** Distance (cm) at which the soft distance observation D/(D+Scale) reads 0.5. */
	static constexpr float ObsDistanceSoftScaleCm = 500.f;
	/** Z error (cm) at which the soft Z error observation dz/(|dz|+Scale) reads +-0.5. */
	static constexpr float ObsZErrorSoftScaleCm = 300.f;

	// Observation offsets (55 floats total, Schema v4)
	static constexpr int32 ObsIdx_TargetDirLocal = 0;        // 3 floats [0..2]   unit dir to target, body frame
	static constexpr int32 ObsIdx_TargetDistanceSoft = 3;    // 1 float  [3]      D/(D+500cm), [0..1)
	static constexpr int32 ObsIdx_WorldZError = 4;           // 1 float  [4]      dz/(|dz|+300cm), (-1..1)
	static constexpr int32 ObsIdx_LocalGravity = 5;          // 3 floats [5..7]
	static constexpr int32 ObsIdx_LocalVelocity = 8;         // 3 floats [8..10]
	static constexpr int32 ObsIdx_WorldZVelocity = 11;       // 1 float  [11]
	static constexpr int32 ObsIdx_LocalAngVelXYZ = 12;       // 3 floats [12..14] (roll, pitch, yaw deg/s / 100)
	static constexpr int32 ObsIdx_ThrusterAuthority = 15;    // 4 floats [15..18] (0=detached/dead, (0..1]=health authority)
	static constexpr int32 ObsIdx_CurrentThrottles = 19;     // 4 floats [19..22]
	static constexpr int32 ObsIdx_CurrentGimbals = 23;       // 4 floats [23..26] (Yaw axis)
	static constexpr int32 ObsIdx_CurrentPitchGimbals = 27;  // 4 floats [27..30] (Pitch axis)
	static constexpr int32 ObsIdx_HeadingErrorSinCos = 31;   // 2 floats [31..32] sin/cos of signed yaw error (desired - forward)
	static constexpr int32 ObsIdx_HasLookAtFlag = 33;        // 1 float  [33]
	static constexpr int32 ObsIdx_DesiredHeadingRate = 34;   // 1 float  [34]     desired-heading yaw rate (deg/s / 100)
	static constexpr int32 ObsIdx_LocalAcceleration = 35;    // 3 floats [35..37]
	static constexpr int32 ObsIdx_TargetVelocityLocal = 38;  // 3 floats [38..40] target world velocity in body frame / MaxSpeed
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
	 * Per-slot hover trims that produce the required lift with zero roll/pitch torque about the system COM (level
	 * hover, neutral gimbals). Minimum-norm throttle solution of 3 constraints (body-Z force, body-X torque, body-Y
	 * torque): exact for 3 operational thrusters, the most even distribution for 4.
	 *
	 * @param ThrustDirsBody   Unit thrust direction per slot in body space (neutral gimbal).
	 * @param LeverArmsBodyCm  Thrust application point minus system COM per slot, body space (cm).
	 * @param MaxThrusts       Effective max thrust per slot (UE force units); <= 0 marks a non-operational slot.
	 * @param RequiredLift     System mass * gravity (UE force units).
	 * @param OutTrims         Per-slot trims (0 for non-operational slots). Only meaningful when true is returned.
	 * @return True when a balanced solution exists with every operational trim inside [0, 0.98].
	 */
	static bool ComputeMomentBalancedHoverTrims(
		const TArray<FVector>& ThrustDirsBody,
		const TArray<FVector>& LeverArmsBodyCm,
		const TArray<float>& MaxThrusts,
		float RequiredLift,
		TArray<float>& OutTrims);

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
	 * Per-slot trim variant: in residual mode raw 0 maps to PerSlotHoverTrims[i] for each thruster, and the
	 * residual half-range is resolved per slot so raw [-1, 1] always spans the full [0, 1] throttle range.
	 */
	static FDroneActionConversionResult ConvertRawPolicyAction(
		const TArray<float>& RawPolicyOutputs,
		const TArray<float>& PerSlotHoverTrims,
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
