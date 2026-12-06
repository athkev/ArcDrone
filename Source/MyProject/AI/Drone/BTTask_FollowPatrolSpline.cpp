#include "BTTask_FollowPatrolSpline.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "Components/SplineComponent.h"
#include "MyProject/AI/Drone/DronePawn.h"
#include "NavigationPath.h"
#include "NavigationSystem.h"
#include "AIController.h"
#include "DrawDebugHelpers.h"

UBTTask_FollowPatrolSpline::UBTTask_FollowPatrolSpline()
{
	NodeName = "Follow Patrol Spline";
	bNotifyTick = true;
	bCreateNodeInstance = true;
}

EBTNodeResult::Type UBTTask_FollowPatrolSpline::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	UBlackboardComponent* BB = OwnerComp.GetBlackboardComponent();
	if (!BB) return EBTNodeResult::Failed;

	AActor* SplineActor = Cast<AActor>(BB->GetValueAsObject(SplineActorKey.SelectedKeyName));
	if (!SplineActor) return EBTNodeResult::Failed;

	USplineComponent* SplineComp = SplineActor->FindComponentByClass<USplineComponent>();
	if (!SplineComp) return EBTNodeResult::Failed;

	int32 CurrentIndex = BB->GetValueAsInt(SplineIndexKey.SelectedKeyName);
	const int32 NumPoints = SplineComp->GetNumberOfSplinePoints();

	if (NumPoints == 0) return EBTNodeResult::Failed;

	// Stale or out-of-range index (e.g. after BT reload): restart from 0.
	if (CurrentIndex < 0 || CurrentIndex >= NumPoints)
	{
		CurrentIndex = 0;
	}

	CurrentSplineDistance = SplineComp->GetDistanceAlongSplineAtSplinePoint(CurrentIndex);
	CachedPathPoints.Empty();
	CurrentWaypointIndex = 0;
	LastPathCalculationTime = -999.f;
	bHasInterpolatedTarget = false;
	InterpolatedTargetLocation = FVector::ZeroVector;
	const FVector TargetLoc = SplineComp->GetLocationAtDistanceAlongSpline(CurrentSplineDistance, ESplineCoordinateSpace::World);
	FVector InitialTargetLoc = TargetLoc;
	FNavLocation InitialProjected;
	if (UNavigationSystemV1* NavSys = UNavigationSystemV1::GetCurrent(GetWorld()))
	{
		if (NavSys->ProjectPointToNavigation(TargetLoc, InitialProjected, FVector(500.f, 500.f, 2000.f)))
		{
			const float HoverOffset = TargetLoc.Z - InitialProjected.Location.Z;
			InitialTargetLoc = InitialProjected.Location;
			InitialTargetLoc.Z += HoverOffset;
		}
	}
	BB->SetValueAsVector(TargetLocationKey.SelectedKeyName, InitialTargetLoc);
	if (AAIController* AI = OwnerComp.GetAIOwner())
	{
		if (ADronePawn* Drone = Cast<ADronePawn>(AI->GetPawn()))
		{
			Drone->SetCommanderTargetLocation(TargetLoc);
			Drone->SetCommanderLookAtVector(TargetLoc);
		}
	}

	return EBTNodeResult::InProgress;
}

void UBTTask_FollowPatrolSpline::TickTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory, float DeltaSeconds)
{
	UBlackboardComponent* BB = OwnerComp.GetBlackboardComponent();
	APawn* ControlledPawn = OwnerComp.GetAIOwner() ? OwnerComp.GetAIOwner()->GetPawn() : nullptr;

	if (!BB || !ControlledPawn)
	{
		FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		return;
	}

	FVector PawnLoc = ControlledPawn->GetActorLocation();
	AActor* SplineActor = Cast<AActor>(BB->GetValueAsObject(SplineActorKey.SelectedKeyName));
	USplineComponent* SplineComp = SplineActor ? SplineActor->FindComponentByClass<USplineComponent>() : nullptr;
	if (!SplineComp)
	{
		FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		return;
	}

	const float SplineLength = SplineComp->GetSplineLength();
	if (SplineLength <= KINDA_SMALL_NUMBER)
	{
		FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		return;
	}

	const int32 NumPoints = SplineComp->GetNumberOfSplinePoints();
	if (NumPoints <= 0)
	{
		FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		return;
	}

	const float EndDistance = SplineComp->GetDistanceAlongSplineAtSplinePoint(NumPoints - 1);
	const bool bClosedLoop = SplineComp->IsClosedLoop();
	const float DistanceStep = FMath::Max(0.f, SplineTargetSpeed) * DeltaSeconds;
	const float CatchupDistance = AcceptanceRadius * CatchupDistanceMultiplier;
	const FVector CurrentSplineTarget = SplineComp->GetLocationAtDistanceAlongSpline(CurrentSplineDistance, ESplineCoordinateSpace::World);
	const bool bCaughtUpToCurrentTarget = FVector::Dist(PawnLoc, CurrentSplineTarget) <= CatchupDistance;

	float PreviousDistance = CurrentSplineDistance;
	if (!bAdvanceSplineWhenCaughtUp || bCaughtUpToCurrentTarget)
	{
		CurrentSplineDistance += DistanceStep;
	}

	if (bClosedLoop)
	{
		CurrentSplineDistance = FMath::Fmod(CurrentSplineDistance, SplineLength);
		if (CurrentSplineDistance < 0.f)
		{
			CurrentSplineDistance += SplineLength;
		}
	}
	else
	{
		CurrentSplineDistance = FMath::Clamp(CurrentSplineDistance, 0.f, EndDistance);
	}

	const FVector RawFinalTarget = SplineComp->GetLocationAtDistanceAlongSpline(CurrentSplineDistance, ESplineCoordinateSpace::World);
	FVector FinalTarget = RawFinalTarget;
	FNavLocation FinalProjected;
	if (UNavigationSystemV1* LocalNavSys = UNavigationSystemV1::GetCurrent(GetWorld()))
	{
		if (LocalNavSys->ProjectPointToNavigation(RawFinalTarget, FinalProjected, FVector(500.f, 500.f, 2000.f)))
		{
			const float HoverOffset = RawFinalTarget.Z - FinalProjected.Location.Z;
			FinalTarget = FinalProjected.Location;
			FinalTarget.Z += HoverOffset;
		}
	}
	BB->SetValueAsVector(TargetLocationKey.SelectedKeyName, FinalTarget);

	if (bClosedLoop && CurrentSplineDistance < PreviousDistance)
	{
		BB->SetValueAsInt(SplineIndexKey.SelectedKeyName, 0);
	}
	else
	{
		// UE version-safe point index resolution (avoids relying on optional spline APIs).
		int32 CurrentIndex = 0;
		for (int32 PointIdx = 1; PointIdx < NumPoints; ++PointIdx)
		{
			const float PointDistance = SplineComp->GetDistanceAlongSplineAtSplinePoint(PointIdx);
			if (CurrentSplineDistance < PointDistance)
			{
				break;
			}
			CurrentIndex = PointIdx;
		}
		BB->SetValueAsInt(SplineIndexKey.SelectedKeyName, CurrentIndex);
	}

	if (!bClosedLoop && CurrentSplineDistance >= EndDistance - KINDA_SMALL_NUMBER)
	{
		const FVector EndPoint = SplineComp->GetLocationAtSplinePoint(NumPoints - 1, ESplineCoordinateSpace::World);
		if (FVector::Dist(PawnLoc, EndPoint) <= AcceptanceRadius)
		{
			// Open spline completed: restart index for next patrol entry and finish.
			BB->SetValueAsInt(SplineIndexKey.SelectedKeyName, 0);
			FinishLatentTask(OwnerComp, EBTNodeResult::Succeeded);
			return;
		}
	}

	UNavigationSystemV1* NavSys = UNavigationSystemV1::GetCurrent(GetWorld());
	if (!NavSys)
	{
		FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		return;
	}

	const float CurrentTime = GetWorld()->GetTimeSeconds();
	if (CachedPathPoints.IsEmpty() || CurrentTime - LastPathCalculationTime > PathRebuildInterval)
	{
		LastPathCalculationTime = CurrentTime;

		if (!bCaughtUpToCurrentTarget)
		{
			// Match FollowNavPath behavior: ground query points for NavMesh, then re-apply hover offset.
			FVector StartLoc = PawnLoc;
			FNavLocation ProjectedStart;
			if (NavSys->ProjectPointToNavigation(PawnLoc, ProjectedStart, FVector(500.f, 500.f, 2000.f)))
			{
				StartLoc = ProjectedStart.Location;
			}

			FVector EndLoc = FinalTarget;
			FNavLocation ProjectedEnd;
			if (NavSys->ProjectPointToNavigation(FinalTarget, ProjectedEnd, FVector(500.f, 500.f, 2000.f)))
			{
				EndLoc = ProjectedEnd.Location;
			}

			UNavigationPath* Path = NavSys->FindPathToLocationSynchronously(GetWorld(), StartLoc, EndLoc);
			if (Path && Path->PathPoints.Num() > 1)
			{
				CachedPathPoints = Path->PathPoints;
				const float TargetHoverOffset = FinalTarget.Z - EndLoc.Z;
				for (FVector& PathPoint : CachedPathPoints)
				{
					PathPoint.Z += TargetHoverOffset;
				}
				CurrentWaypointIndex = 1;
			}
			else
			{
				CachedPathPoints.Empty();
			}
		}
	}

	FVector NextPoint = FinalTarget;
	if (CachedPathPoints.Num() > 0 && CurrentWaypointIndex < CachedPathPoints.Num())
	{
		NextPoint = CachedPathPoints[CurrentWaypointIndex];
		if (FVector::Dist(PawnLoc, NextPoint) < AcceptanceRadius * 1.5f)
		{
			CurrentWaypointIndex++;
			NextPoint = CurrentWaypointIndex < CachedPathPoints.Num()
				? CachedPathPoints[CurrentWaypointIndex]
				: FinalTarget;
		}
	}
	else if (CachedPathPoints.IsEmpty())
	{
		// If nav path is unavailable this tick, hold current command instead of forcing direct line through obstacles.
		NextPoint = bHasInterpolatedTarget ? InterpolatedTargetLocation : FinalTarget;
	}

	if (bDrawPathDebug)
	{
		for (int32 i = CurrentWaypointIndex; i < CachedPathPoints.Num(); ++i)
		{
			DrawDebugSphere(GetWorld(), CachedPathPoints[i], 20.f, 8, FColor::Purple, false, 0.1f);
			const FVector LineStart = (i == CurrentWaypointIndex) ? PawnLoc : CachedPathPoints[i - 1];
			DrawDebugLine(GetWorld(), LineStart, CachedPathPoints[i], FColor::Purple, false, 0.1f, 0, 2.0f);
		}
		DrawDebugSphere(GetWorld(), NextPoint, 45.f, 12, FColor::Yellow, false, 0.1f);
	}

	if (ADronePawn* Drone = Cast<ADronePawn>(ControlledPawn))
	{
		float LookAheadDist = PathLookAheadDistance;

		FVector CommandTarget = NextPoint;

		// Use a hysteresis threshold (2x CatchupDistance) to prevent rapidly toggling
		// between direct spline follow and pure pursuit when the drone is riding the catchup threshold.
		const FVector SplineBaseTarget = SplineComp->GetLocationAtDistanceAlongSpline(CurrentSplineDistance, ESplineCoordinateSpace::World);
		bool bShouldUseDirectSpline = FVector::Dist(PawnLoc, SplineBaseTarget) <= CatchupDistance * 2.0f;

		if (bShouldUseDirectSpline)
		{
			// BYPASS NAVMESH & PURE PURSUIT: We are on the spline! 
			// Smoothly and continuously calculate the exact mathematical target on the spline 
			// every single frame without snapping to a static CachedPath interval.
			float LookaheadDist = CurrentSplineDistance + PathLookAheadDistance;
			if (bClosedLoop) LookaheadDist = FMath::Fmod(LookaheadDist, SplineLength);
			else LookaheadDist = FMath::Clamp(LookaheadDist, 0.f, EndDistance);

			CommandTarget = SplineComp->GetLocationAtDistanceAlongSpline(LookaheadDist, ESplineCoordinateSpace::World);
		}
		else if (CachedPathPoints.Num() > 1)
		{
			// --- PURE PURSUIT ALGORITHM ---
			float ClosestSq = UE_BIG_NUMBER;
			int32 ClosestSegment = 0;
			FVector ClosestPoint = CachedPathPoints[0];

			for (int32 i = 0; i < CachedPathPoints.Num() - 1; ++i)
			{
				const FVector& A = CachedPathPoints[i];
				const FVector& B = CachedPathPoints[i + 1];
				
				FVector Segment = B - A;
				float SegmentLengthSq = Segment.SizeSquared();
				FVector Pt;
				if (SegmentLengthSq < KINDA_SMALL_NUMBER) { Pt = A; }
				else
				{
					float t = FMath::Clamp(FVector::DotProduct(PawnLoc - A, Segment) / SegmentLengthSq, 0.0f, 1.0f);
					Pt = A + t * Segment;
				}

				float DistSq = FVector::DistSquared(PawnLoc, Pt);
				if (DistSq < ClosestSq)
				{
					ClosestSq = DistSq;
					ClosestSegment = i;
					ClosestPoint = Pt;
				}
			}

			float RemainingDist = LookAheadDist;
			FVector CurrentPt = ClosestPoint;
			bool bFoundTarget = false;
			
			for (int32 i = ClosestSegment; i < CachedPathPoints.Num() - 1; ++i)
			{
				const FVector& SegmentEnd = CachedPathPoints[i + 1];
				float DistToEnd = FVector::Dist(CurrentPt, SegmentEnd);

				if (RemainingDist <= DistToEnd)
				{
					FVector Dir = (SegmentEnd - CurrentPt).GetSafeNormal();
					CommandTarget = CurrentPt + Dir * RemainingDist;
					bFoundTarget = true;
					break;
				}
				else
				{
					RemainingDist -= DistToEnd;
					CurrentPt = SegmentEnd;
				}
			}

			if (!bFoundTarget)
			{
				CommandTarget = CachedPathPoints.Last();
			}
		}

		// --- COLLISION AVOIDANCE SWEEP ---
		FHitResult AvoidanceHit;
		FCollisionShape SphereShape = FCollisionShape::MakeSphere(200.f);
		FCollisionQueryParams SweepParams;
		SweepParams.AddIgnoredActor(ControlledPawn);
		
		bool bHit = GetWorld()->SweepSingleByChannel(AvoidanceHit, PawnLoc, CommandTarget, FQuat::Identity, ECC_WorldStatic, SphereShape, SweepParams);
		
		if (bHit && AvoidanceHit.ImpactNormal.Z < 0.7f)
		{
			FVector PushDir = AvoidanceHit.ImpactNormal;
			PushDir.Z = 0.f; 
			PushDir.Normalize();
			
			FVector WideTarget = AvoidanceHit.Location + PushDir * 400.f;
			
			bool bWideHit = GetWorld()->SweepSingleByChannel(AvoidanceHit, PawnLoc, WideTarget, FQuat::Identity, ECC_WorldStatic, SphereShape, SweepParams);
			if (!bWideHit || AvoidanceHit.ImpactNormal.Z >= 0.7f)
			{
				CommandTarget = WideTarget;
			}
			else
			{
				CommandTarget = AvoidanceHit.Location; 
			}
		}

		Drone->SetCommanderTargetLocation(CommandTarget);
		Drone->SetCommanderLookAtVector(CommandTarget);
	}
}
