#pragma once

#include "CoreMinimal.h"

class APawn;
class UNavigationSystemV1;
class UWorld;

UENUM(BlueprintType)
enum class EDroneNavPathResult : uint8
{
	DirectPathClear,
	NavMeshPathFound,
	BlockedNoSafePath,
	NavigationUnavailable,
	InvalidInput
};

/** Shared nav path build + pure pursuit used by BT follow tasks and combat chase. */
struct FDroneNavPathState
{
	TArray<FVector> CachedPathPoints;
	int32 CurrentWaypointIndex = 0;
	float LastPathCalculationTime = 0.f;
	EDroneNavPathResult LastResult = EDroneNavPathResult::InvalidInput;
};

struct FDroneNavPathBuildParams
{
	float PathRebuildInterval = 1.5f;
	float AcceptanceRadius = 200.f;
	/** If <= 0, resolved automatically from ADronePawn::GetNavigationEnvelopeRadiusCm(). */
	float SweepSphereRadius = 0.f;
	float BisectorPushCm = 150.f;
	bool bAllowPartialNavPath = false;
};

struct FDronePurePursuitParams
{
	float PathLookAheadDistance = 400.f;
	float LookAheadTimeHorizon = 0.6f;
	float PathLookAheadMaxDistance = 1500.f;
	float MaxCrossTrackError = 300.f;
	/** If <= 0, resolved automatically from ADronePawn::GetNavigationEnvelopeRadiusCm(). */
	float SweepSphereRadius = 0.f;
};

class MYPROJECT_API FDroneNavFollowUtils
{
public:
	/** Resolves authoritative mesh-independent clearance radius (cm) for the pawn. */
	static float ResolvePawnEnvelopeRadiusCm(const APawn* ControlledPawn, float OverrideRadiusCm = 0.f);

	/** Builds consistent collision query params covering WorldStatic, WorldDynamic, PhysicsBody, and Pawn while ignoring pawn & its thruster assemblies. */
	static void BuildNavigationQueryParams(
		const APawn* ControlledPawn,
		FCollisionObjectQueryParams& OutObjectParams,
		FCollisionQueryParams& OutQueryParams);

	/** Converts EDroneNavPathResult to a stable status string for Blackboard and telemetry. */
	static FString NavResultToString(EDroneNavPathResult Result);

	/**
	 * Rebuilds path only when stale. Never synthesizes an unsafe straight-line path when
	 * the direct sweep was blocked and NavMesh failed.
	 */
	static EDroneNavPathResult RebuildPathIfStale(
		UWorld* World,
		UNavigationSystemV1* NavSys,
		APawn* ControlledPawn,
		const FVector& PawnLoc,
		const FVector& FinalTarget,
		float CurrentTime,
		FDroneNavPathState& PathState,
		const FDroneNavPathBuildParams& Params);

	static FVector AdvanceWaypointAlongPath(
		const FVector& PawnLoc,
		FDroneNavPathState& PathState,
		const FVector& FinalTarget,
		float AcceptanceRadius);

	static FVector ComputePurePursuitCommand(
		UWorld* World,
		APawn* ControlledPawn,
		const FVector& PawnLoc,
		const TArray<FVector>& PathPoints,
		float ActiveSpeedLimitCmSec,
		const FDronePurePursuitParams& Params,
		bool* bOutForcePathRebuild = nullptr);

	static float ResolveLookAheadDistanceCm(float ActiveSpeedLimitCmSec, const FDronePurePursuitParams& Params);

	static FVector ElevateNavPointAboveFloor(
		UWorld* World,
		const FVector& NavPoint,
		AActor* IgnoreActor,
		float MinHeightOffset,
		float MaxHeightOffset,
		const FVector& ReferenceActorLoc);
};
