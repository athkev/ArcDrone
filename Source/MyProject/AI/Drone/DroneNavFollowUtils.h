#pragma once

#include "CoreMinimal.h"

class APawn;
class UNavigationSystemV1;
class UWorld;

/** Shared nav path build + pure pursuit used by BT follow tasks and combat chase. */
struct FDroneNavPathState
{
	TArray<FVector> CachedPathPoints;
	int32 CurrentWaypointIndex = 0;
	float LastPathCalculationTime = 0.f;
};

struct FDroneNavPathBuildParams
{
	float PathRebuildInterval = 1.5f;
	float AcceptanceRadius = 200.f;
	float SweepSphereRadius = 200.f;
	float BisectorPushCm = 150.f;
};

struct FDronePurePursuitParams
{
	float PathLookAheadDistance = 400.f;
	float LookAheadTimeHorizon = 0.6f;
	float PathLookAheadMaxDistance = 1500.f;
	float MaxCrossTrackError = 300.f;
	float SweepSphereRadius = 200.f;
};

class MYPROJECT_API FDroneNavFollowUtils
{
public:
	static bool RebuildPathIfStale(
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
