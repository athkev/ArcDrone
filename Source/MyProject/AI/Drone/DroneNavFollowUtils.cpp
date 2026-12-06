#include "DroneNavFollowUtils.h"
#include "GameFramework/Pawn.h"
#include "NavigationSystem.h"
#include "NavigationPath.h"
#include "Engine/World.h"
#include "MyProject/AI/Drone/DronePawn.h"

bool FDroneNavFollowUtils::RebuildPathIfStale(
	UWorld* World,
	UNavigationSystemV1* NavSys,
	APawn* ControlledPawn,
	const FVector& PawnLoc,
	const FVector& FinalTarget,
	float CurrentTime,
	FDroneNavPathState& PathState,
	const FDroneNavPathBuildParams& Params)
{
	if (!World || !NavSys || !ControlledPawn)
	{
		return false;
	}

	if (!PathState.CachedPathPoints.IsEmpty()
		&& CurrentTime - PathState.LastPathCalculationTime <= Params.PathRebuildInterval)
	{
		return true;
	}

	PathState.LastPathCalculationTime = CurrentTime;

	bool bFoundDirectPath = false;
	FHitResult SweepHit;
	const FCollisionShape SphereShape = FCollisionShape::MakeSphere(Params.SweepSphereRadius);
	FCollisionQueryParams QueryParams;
	QueryParams.AddIgnoredActor(ControlledPawn);

	const bool bHit = World->SweepSingleByChannel(
		SweepHit, PawnLoc, FinalTarget, FQuat::Identity, ECC_WorldStatic, SphereShape, QueryParams);
	if (!bHit)
	{
		PathState.CachedPathPoints.Empty();
		PathState.CachedPathPoints.Add(PawnLoc);
		PathState.CachedPathPoints.Add(FinalTarget);
		PathState.CurrentWaypointIndex = 1;
		return true;
	}

	FVector StartLoc = PawnLoc;
	FNavLocation ProjectedStart;
	if (NavSys->ProjectPointToNavigation(PawnLoc, ProjectedStart, FVector(500.f, 500.f, 50000.f)))
	{
		StartLoc = ProjectedStart.Location;
	}

	FVector EndLoc = FinalTarget;
	FNavLocation ProjectedEnd;
	if (NavSys->ProjectPointToNavigation(FinalTarget, ProjectedEnd, FVector(500.f, 500.f, 50000.f)))
	{
		EndLoc = ProjectedEnd.Location;
	}

	UNavigationPath* Path = NavSys->FindPathToLocationSynchronously(World, StartLoc, EndLoc);
	if (Path && Path->PathPoints.Num() > 1 && Path->IsValid())
	{
		PathState.CachedPathPoints = Path->PathPoints;

		if (PathState.CachedPathPoints.Num() >= 3)
		{
			for (int32 i = 1; i < PathState.CachedPathPoints.Num() - 1; ++i)
			{
				const FVector Prev = PathState.CachedPathPoints[i - 1];
				const FVector Curr = PathState.CachedPathPoints[i];
				const FVector Next = PathState.CachedPathPoints[i + 1];

				const FVector Prev2D(Prev.X, Prev.Y, 0.f);
				const FVector Curr2D(Curr.X, Curr.Y, 0.f);
				const FVector Next2D(Next.X, Next.Y, 0.f);

				const FVector DirIn = (Curr2D - Prev2D).GetSafeNormal();
				const FVector DirOut = (Next2D - Curr2D).GetSafeNormal();

				if (FVector::DotProduct(DirIn, DirOut) < 0.98f)
				{
					const FVector Bisector = (DirIn - DirOut).GetSafeNormal();
					const FVector OffsetPoint = Curr + Bisector * Params.BisectorPushCm;

					FNavLocation ProjectedOffset;
					if (NavSys->ProjectPointToNavigation(OffsetPoint, ProjectedOffset, FVector(200.f, 200.f, 500.f)))
					{
						PathState.CachedPathPoints[i] = ProjectedOffset.Location;
					}
				}
			}
		}

		const float TargetHoverOffset = FinalTarget.Z - EndLoc.Z;
		for (FVector& Pt : PathState.CachedPathPoints)
		{
			Pt.Z += TargetHoverOffset;
		}
		PathState.CurrentWaypointIndex = 1;
		return true;
	}

	PathState.CachedPathPoints.Empty();
	PathState.CachedPathPoints.Add(PawnLoc);
	PathState.CachedPathPoints.Add(FinalTarget);
	PathState.CurrentWaypointIndex = 1;
	return true;
}

FVector FDroneNavFollowUtils::AdvanceWaypointAlongPath(
	const FVector& PawnLoc,
	FDroneNavPathState& PathState,
	const FVector& FinalTarget,
	float AcceptanceRadius)
{
	if (PathState.CachedPathPoints.IsEmpty())
	{
		return FinalTarget;
	}

	if (PathState.CurrentWaypointIndex >= PathState.CachedPathPoints.Num())
	{
		return FinalTarget;
	}

	FVector NextPoint = PathState.CachedPathPoints[PathState.CurrentWaypointIndex];
	if (FVector::Dist(PawnLoc, NextPoint) < AcceptanceRadius * 1.5f)
	{
		PathState.CurrentWaypointIndex++;
		if (PathState.CurrentWaypointIndex < PathState.CachedPathPoints.Num())
		{
			NextPoint = PathState.CachedPathPoints[PathState.CurrentWaypointIndex];
		}
		else
		{
			NextPoint = FinalTarget;
		}
	}
	return NextPoint;
}

float FDroneNavFollowUtils::ResolveLookAheadDistanceCm(float ActiveSpeedLimitCmSec, const FDronePurePursuitParams& Params)
{
	return FMath::Clamp(
		ActiveSpeedLimitCmSec * Params.LookAheadTimeHorizon,
		Params.PathLookAheadDistance,
		Params.PathLookAheadMaxDistance);
}

FVector FDroneNavFollowUtils::ComputePurePursuitCommand(
	UWorld* World,
	APawn* ControlledPawn,
	const FVector& PawnLoc,
	const TArray<FVector>& PathPoints,
	float ActiveSpeedLimitCmSec,
	const FDronePurePursuitParams& Params,
	bool* bOutForcePathRebuild)
{
	if (bOutForcePathRebuild)
	{
		*bOutForcePathRebuild = false;
	}

	if (PathPoints.Num() < 2)
	{
		return PathPoints.Num() > 0 ? PathPoints.Last() : PawnLoc;
	}

	const float LookAheadDist = ResolveLookAheadDistanceCm(ActiveSpeedLimitCmSec, Params);

	float ClosestSq = UE_BIG_NUMBER;
	int32 ClosestSegment = 0;
	FVector ClosestPoint = PathPoints[0];

	for (int32 i = 0; i < PathPoints.Num() - 1; ++i)
	{
		const FVector& A = PathPoints[i];
		const FVector& B = PathPoints[i + 1];
		const FVector Segment = B - A;
		const float SegmentLengthSq = Segment.SizeSquared();
		FVector Pt;
		if (SegmentLengthSq < KINDA_SMALL_NUMBER)
		{
			Pt = A;
		}
		else
		{
			const float t = FMath::Clamp(FVector::DotProduct(PawnLoc - A, Segment) / SegmentLengthSq, 0.0f, 1.0f);
			Pt = A + t * Segment;
		}

		const float DistSq = FVector::DistSquared(PawnLoc, Pt);
		if (DistSq < ClosestSq)
		{
			ClosestSq = DistSq;
			ClosestSegment = i;
			ClosestPoint = Pt;
		}
	}

	if (bOutForcePathRebuild && FMath::Sqrt(ClosestSq) > Params.MaxCrossTrackError)
	{
		*bOutForcePathRebuild = true;
	}

	float RemainingDist = LookAheadDist;
	FVector CurrentPt = ClosestPoint;
	FVector CommandTarget = PathPoints.Last();

	for (int32 i = ClosestSegment; i < PathPoints.Num() - 1; ++i)
	{
		const FVector& SegmentEnd = PathPoints[i + 1];
		const float DistToEnd = FVector::Dist(CurrentPt, SegmentEnd);

		if (RemainingDist <= DistToEnd)
		{
			const FVector Dir = (SegmentEnd - CurrentPt).GetSafeNormal();
			CommandTarget = CurrentPt + Dir * RemainingDist;
			break;
		}

		RemainingDist -= DistToEnd;
		CurrentPt = SegmentEnd;
	}

	if (World && ControlledPawn)
	{
		FHitResult AvoidanceHit;
		const FCollisionShape SphereShape = FCollisionShape::MakeSphere(Params.SweepSphereRadius);
		FCollisionQueryParams QueryParams;
		QueryParams.AddIgnoredActor(ControlledPawn);

		const bool bHit = World->SweepSingleByChannel(
			AvoidanceHit, PawnLoc, CommandTarget, FQuat::Identity, ECC_WorldStatic, SphereShape, QueryParams);

		if (bHit && AvoidanceHit.ImpactNormal.Z < 0.7f)
		{
			FVector PushDir = AvoidanceHit.ImpactNormal;
			PushDir.Z = 0.f;
			PushDir.Normalize();

			const FVector WideTarget = AvoidanceHit.Location + PushDir * 400.f;
			const bool bWideHit = World->SweepSingleByChannel(
				AvoidanceHit, PawnLoc, WideTarget, FQuat::Identity, ECC_WorldStatic, SphereShape, QueryParams);
			if (!bWideHit || AvoidanceHit.ImpactNormal.Z >= 0.7f)
			{
				CommandTarget = WideTarget;
			}
			else
			{
				CommandTarget = ClosestPoint;
			}
		}
	}

	return CommandTarget;
}

FVector FDroneNavFollowUtils::ElevateNavPointAboveFloor(
	UWorld* World,
	const FVector& NavPoint,
	AActor* IgnoreActor,
	float MinHeightOffset,
	float MaxHeightOffset,
	const FVector& ReferenceActorLoc)
{
	FVector Result = NavPoint;
	if (!World)
	{
		return Result;
	}

	FHitResult FloorHit;
	FCollisionQueryParams FloorParams;
	if (IgnoreActor)
	{
		FloorParams.AddIgnoredActor(IgnoreActor);
	}

	const FVector TraceStart = NavPoint + FVector(0.f, 0.f, 500.f);
	const FVector TraceEnd = NavPoint - FVector(0.f, 0.f, 50000.f);
	if (World->LineTraceSingleByChannel(FloorHit, TraceStart, TraceEnd, ECC_WorldStatic, FloorParams))
	{
		const float HoverOffset = FMath::RandRange(MinHeightOffset, MaxHeightOffset);
		Result.Z = FMath::Max(FloorHit.Location.Z + HoverOffset, ReferenceActorLoc.Z + MinHeightOffset);
	}
	else
	{
		Result.Z = FMath::Max(NavPoint.Z, ReferenceActorLoc.Z + MinHeightOffset);
	}
	return Result;
}
