#include "BTTask_FollowPatrolSpline.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_String.h"
#include "Components/SplineComponent.h"
#include "MyProject/AI/Drone/DronePawn.h"
#include "MyProject/AI/Drone/DroneNavFollowUtils.h"
#include "NavigationSystem.h"
#include "AIController.h"
#include "DrawDebugHelpers.h"

UBTTask_FollowPatrolSpline::UBTTask_FollowPatrolSpline()
{
	NodeName = "Follow Patrol Spline";
	bNotifyTick = true;
	bCreateNodeInstance = true;
	NavRouteStatusKey.SelectedKeyName = TEXT("NavRouteStatus");
	NavRouteStatusKey.AddStringFilter(this, GET_MEMBER_NAME_CHECKED(UBTTask_FollowPatrolSpline, NavRouteStatusKey));
}

EBTNodeResult::Type UBTTask_FollowPatrolSpline::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	UBlackboardComponent* BB = OwnerComp.GetBlackboardComponent();
	if (!BB) return EBTNodeResult::Failed;

	AActor* SplineActor = Cast<AActor>(BB->GetValueAsObject(SplineActorKey.SelectedKeyName));
	if (!IsValid(SplineActor) || SplineActor->IsActorBeingDestroyed()) return EBTNodeResult::Failed;

	USplineComponent* SplineComp = SplineActor->FindComponentByClass<USplineComponent>();
	if (!SplineComp) return EBTNodeResult::Failed;

	int32 CurrentIndex = BB->GetValueAsInt(SplineIndexKey.SelectedKeyName);
	const int32 NumPoints = SplineComp->GetNumberOfSplinePoints();

	if (NumPoints == 0) return EBTNodeResult::Failed;

	if (CurrentIndex < 0 || CurrentIndex >= NumPoints)
	{
		CurrentIndex = 0;
	}

	CurrentSplineDistance = SplineComp->GetDistanceAlongSplineAtSplinePoint(CurrentIndex);
	NavPathState = FDroneNavPathState();
	NavPathState.LastPathCalculationTime = -999.f;
	BlockedElapsedSec = 0.f;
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
			Drone->SetCommanderTargetLocation(InitialTargetLoc);
			Drone->SetCommanderLookAtVector(InitialTargetLoc);
		}
	}

	return EBTNodeResult::InProgress;
}

EBTNodeResult::Type UBTTask_FollowPatrolSpline::AbortTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	NavPathState = FDroneNavPathState();
	BlockedElapsedSec = 0.f;

	if (AAIController* AI = OwnerComp.GetAIOwner())
	{
		if (ADronePawn* Drone = Cast<ADronePawn>(AI->GetPawn()))
		{
			const UPrimitiveComponent* Body = Drone->GetPhysicsBody();
			const FVector HoldLoc = Body ? Body->GetComponentLocation() : Drone->GetActorLocation();
			Drone->SetCommanderTargetLocation(HoldLoc);
			if (bClearLookAtOnAbort)
			{
				Drone->ClearCommanderLookAtTarget();
			}
		}
	}

	return EBTNodeResult::Aborted;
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

	ADronePawn* Drone = Cast<ADronePawn>(ControlledPawn);
	const UPrimitiveComponent* PhysBody = Drone ? Drone->GetPhysicsBody() : nullptr;
	const FVector PawnLoc = PhysBody ? PhysBody->GetComponentLocation() : ControlledPawn->GetActorLocation();

	AActor* SplineActor = Cast<AActor>(BB->GetValueAsObject(SplineActorKey.SelectedKeyName));
	USplineComponent* SplineComp = (IsValid(SplineActor) && !SplineActor->IsActorBeingDestroyed())
		? SplineActor->FindComponentByClass<USplineComponent>()
		: nullptr;
	if (!SplineComp)
	{
		if (Drone)
		{
			Drone->SetCommanderTargetLocation(PawnLoc);
			Drone->ClearCommanderLookAtTarget();
		}
		FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		return;
	}

	const float SplineLength = SplineComp->GetSplineLength();
	const int32 NumPoints = SplineComp->GetNumberOfSplinePoints();
	if (SplineLength <= KINDA_SMALL_NUMBER || NumPoints <= 0)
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

	const float PreviousDistance = CurrentSplineDistance;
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
			BB->SetValueAsInt(SplineIndexKey.SelectedKeyName, 0);
			FinishLatentTask(OwnerComp, EBTNodeResult::Succeeded);
			return;
		}
	}

	const float EnvelopeRadius = FDroneNavFollowUtils::ResolvePawnEnvelopeRadiusCm(ControlledPawn);
	const FVector SplineBaseTarget = SplineComp->GetLocationAtDistanceAlongSpline(CurrentSplineDistance, ESplineCoordinateSpace::World);
	const bool bShouldUseDirectSpline = FVector::Dist(PawnLoc, SplineBaseTarget) <= CatchupDistance * 2.0f;

	FVector CommandTarget = PawnLoc;
	EDroneNavPathResult RouteResult = EDroneNavPathResult::DirectPathClear;

	if (bShouldUseDirectSpline)
	{
		float LookaheadDist = CurrentSplineDistance + PathLookAheadDistance;
		if (bClosedLoop)
		{
			LookaheadDist = FMath::Fmod(LookaheadDist, SplineLength);
		}
		else
		{
			LookaheadDist = FMath::Clamp(LookaheadDist, 0.f, EndDistance);
		}
		const FVector CandidateSplinePt = SplineComp->GetLocationAtDistanceAlongSpline(LookaheadDist, ESplineCoordinateSpace::World);

		// Verify direct spline segment with full obstacle sweep; if obstructed, fall through to NavMesh pathing.
		FCollisionObjectQueryParams ObjParams;
		FCollisionQueryParams QueryParams;
		FDroneNavFollowUtils::BuildNavigationQueryParams(ControlledPawn, ObjParams, QueryParams);
		FHitResult DirectHit;
		const bool bDirectBlocked = GetWorld()->SweepSingleByObjectType(
			DirectHit, PawnLoc, CandidateSplinePt, FQuat::Identity, ObjParams, FCollisionShape::MakeSphere(EnvelopeRadius), QueryParams);

		if (!bDirectBlocked)
		{
			CommandTarget = CandidateSplinePt;
			RouteResult = EDroneNavPathResult::DirectPathClear;
		}
		else
		{
			UNavigationSystemV1* NavSys = UNavigationSystemV1::GetCurrent(GetWorld());
			FDroneNavPathBuildParams BuildParams;
			BuildParams.PathRebuildInterval = PathRebuildInterval;
			BuildParams.AcceptanceRadius = AcceptanceRadius;
			BuildParams.SweepSphereRadius = EnvelopeRadius;
			RouteResult = FDroneNavFollowUtils::RebuildPathIfStale(
				GetWorld(), NavSys, ControlledPawn, PawnLoc, CandidateSplinePt, GetWorld()->GetTimeSeconds(), NavPathState, BuildParams);
		}
	}
	else
	{
		UNavigationSystemV1* NavSys = UNavigationSystemV1::GetCurrent(GetWorld());
		FDroneNavPathBuildParams BuildParams;
		BuildParams.PathRebuildInterval = PathRebuildInterval;
		BuildParams.AcceptanceRadius = AcceptanceRadius;
		BuildParams.SweepSphereRadius = EnvelopeRadius;
		RouteResult = FDroneNavFollowUtils::RebuildPathIfStale(
			GetWorld(), NavSys, ControlledPawn, PawnLoc, FinalTarget, GetWorld()->GetTimeSeconds(), NavPathState, BuildParams);
	}

	if (NavRouteStatusKey.SelectedKeyName != NAME_None)
	{
		BB->SetValueAsString(NavRouteStatusKey.SelectedKeyName, FDroneNavFollowUtils::NavResultToString(RouteResult));
	}

	if (RouteResult == EDroneNavPathResult::BlockedNoSafePath
		|| RouteResult == EDroneNavPathResult::NavigationUnavailable
		|| RouteResult == EDroneNavPathResult::InvalidInput)
	{
		if (Drone)
		{
			Drone->SetCommanderTargetLocation(PawnLoc);
		}
		BlockedElapsedSec += DeltaSeconds;
		if (BlockedElapsedSec >= BlockedGraceSeconds)
		{
			FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		}
		return;
	}

	BlockedElapsedSec = 0.f;

	if (!bShouldUseDirectSpline || RouteResult == EDroneNavPathResult::NavMeshPathFound)
	{
		FDroneNavFollowUtils::AdvanceWaypointAlongPath(PawnLoc, NavPathState, FinalTarget, AcceptanceRadius);

		FDronePurePursuitParams PursuitParams;
		PursuitParams.PathLookAheadDistance = PathLookAheadDistance;
		PursuitParams.LookAheadTimeHorizon = 0.6f;
		PursuitParams.PathLookAheadMaxDistance = FMath::Max(PathLookAheadDistance * 2.f, 1200.f);
		PursuitParams.MaxCrossTrackError = 300.f;
		PursuitParams.SweepSphereRadius = EnvelopeRadius;

		const float ActiveSpeed = (Drone && Drone->GetCommanderSpeedLimit() > 1.f)
			? Drone->GetCommanderSpeedLimit()
			: SplineTargetSpeed;

		bool bForceRebuild = false;
		CommandTarget = FDroneNavFollowUtils::ComputePurePursuitCommand(
			GetWorld(), ControlledPawn, PawnLoc, NavPathState.CachedPathPoints, ActiveSpeed, PursuitParams, &bForceRebuild);
		if (bForceRebuild)
		{
			NavPathState.LastPathCalculationTime = -999.f;
		}
	}

	if (bDrawPathDebug)
	{
		for (int32 i = NavPathState.CurrentWaypointIndex; i < NavPathState.CachedPathPoints.Num(); ++i)
		{
			DrawDebugSphere(GetWorld(), NavPathState.CachedPathPoints[i], 20.f, 8, FColor::Purple, false, 0.1f);
			const FVector LineStart = (i == NavPathState.CurrentWaypointIndex) ? PawnLoc : NavPathState.CachedPathPoints[i - 1];
			DrawDebugLine(GetWorld(), LineStart, NavPathState.CachedPathPoints[i], FColor::Purple, false, 0.1f, 0, 2.0f);
		}
		DrawDebugSphere(GetWorld(), CommandTarget, 45.f, 12, FColor::Yellow, false, 0.1f);
	}

	if (Drone)
	{
		Drone->SetCommanderTargetLocation(CommandTarget);
		Drone->SetCommanderLookAtVector(CommandTarget);
	}
}
