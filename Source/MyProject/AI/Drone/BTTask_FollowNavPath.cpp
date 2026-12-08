#include "BTTask_FollowNavPath.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_Vector.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_String.h"
#include "AIController.h"
#include "NavigationSystem.h"
#include "DrawDebugHelpers.h"
#include "MyProject/AI/Drone/DronePawn.h"
#include "MyProject/AI/Drone/DroneNavFollowUtils.h"

UBTTask_FollowNavPath::UBTTask_FollowNavPath()
{
	NodeName = "Follow Nav Path To Target";
	bNotifyTick = true;
	bCreateNodeInstance = true;
	FinalTargetLocationKey.SelectedKeyName = TEXT("MoveTargetLocation");
	FinalTargetLocationKey.AddVectorFilter(this, GET_MEMBER_NAME_CHECKED(UBTTask_FollowNavPath, FinalTargetLocationKey));
	IntermediateWaypointKey.AddVectorFilter(this, GET_MEMBER_NAME_CHECKED(UBTTask_FollowNavPath, IntermediateWaypointKey));
	IntermediateWaypointKey.SelectedKeyName = TEXT("IntermediateWaypoint");
	NavRouteStatusKey.SelectedKeyName = TEXT("NavRouteStatus");
	NavRouteStatusKey.AddStringFilter(this, GET_MEMBER_NAME_CHECKED(UBTTask_FollowNavPath, NavRouteStatusKey));
}

EBTNodeResult::Type UBTTask_FollowNavPath::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	NavPathState = FDroneNavPathState();
	NavPathState.LastPathCalculationTime = -999.f;
	bHasInterpolatedTarget = false;
	InterpolatedTargetLocation = FVector::ZeroVector;
	ArrivalHoldTimer = 0.f;
	BlockedElapsedSec = 0.f;
	bHasSafeCommandTarget = false;
	LastSafeCommandTarget = FVector::ZeroVector;
	return EBTNodeResult::InProgress;
}

EBTNodeResult::Type UBTTask_FollowNavPath::AbortTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	NavPathState = FDroneNavPathState();
	BlockedElapsedSec = 0.f;
	bHasSafeCommandTarget = false;

	if (bHoldCurrentPositionOnAbort)
	{
		if (AAIController* AI = OwnerComp.GetAIOwner())
		{
			if (ADronePawn* Drone = Cast<ADronePawn>(AI->GetPawn()))
			{
				const UPrimitiveComponent* Body = Drone->GetPhysicsBody();
				const FVector HoldLoc = Body ? Body->GetComponentLocation() : Drone->GetActorLocation();
				Drone->SetCommanderTargetLocation(HoldLoc);
			}
		}
	}

	return EBTNodeResult::Aborted;
}

void UBTTask_FollowNavPath::TickTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory, float DeltaSeconds)
{
	UBlackboardComponent* BB = OwnerComp.GetBlackboardComponent();
	APawn* ControlledPawn = OwnerComp.GetAIOwner() ? OwnerComp.GetAIOwner()->GetPawn() : nullptr;

	if (!BB || !ControlledPawn)
	{
		FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		return;
	}

	ADronePawn* Drone = Cast<ADronePawn>(ControlledPawn);
	UPrimitiveComponent* PhysBody = Drone ? Drone->GetPhysicsBody() : nullptr;
	const FVector PawnLoc = PhysBody ? PhysBody->GetComponentLocation() : ControlledPawn->GetActorLocation();
	const FVector FinalTarget = BB->GetValueAsVector(FinalTargetLocationKey.SelectedKeyName);

	if (FVector::Dist(PawnLoc, FinalTarget) <= AcceptanceRadius)
	{
		if (!bRequirePilotStabilizedArrival)
		{
			FinishLatentTask(OwnerComp, EBTNodeResult::Succeeded);
			return;
		}

		const float Speed = PhysBody ? PhysBody->GetPhysicsLinearVelocity().Size() : ControlledPawn->GetVelocity().Size();
		if (Speed <= StabilizedMaxSpeed)
		{
			ArrivalHoldTimer += DeltaSeconds;
			if (ArrivalHoldTimer >= StabilizedHoldTime)
			{
				FinishLatentTask(OwnerComp, EBTNodeResult::Succeeded);
				return;
			}
		}
		else
		{
			ArrivalHoldTimer = 0.f;
		}
	}
	else
	{
		ArrivalHoldTimer = 0.f;
	}

	UNavigationSystemV1* NavSys = UNavigationSystemV1::GetCurrent(GetWorld());
	const float CurrentTime = GetWorld()->GetTimeSeconds();
	FDroneNavPathBuildParams BuildParams;
	BuildParams.PathRebuildInterval = PathRebuildInterval;
	BuildParams.AcceptanceRadius = AcceptanceRadius;
	BuildParams.SweepSphereRadius = FDroneNavFollowUtils::ResolvePawnEnvelopeRadiusCm(ControlledPawn);

	const EDroneNavPathResult NavResult = FDroneNavFollowUtils::RebuildPathIfStale(
		GetWorld(), NavSys, ControlledPawn, PawnLoc, FinalTarget, CurrentTime, NavPathState, BuildParams);

	if (NavRouteStatusKey.SelectedKeyName != NAME_None)
	{
		BB->SetValueAsString(NavRouteStatusKey.SelectedKeyName, FDroneNavFollowUtils::NavResultToString(NavResult));
	}

	if (NavResult == EDroneNavPathResult::BlockedNoSafePath
		|| NavResult == EDroneNavPathResult::NavigationUnavailable
		|| NavResult == EDroneNavPathResult::InvalidInput)
	{
		// Never silently command a straight line through blocking geometry.
		// Hold safely for BlockedGraceSeconds, then fail so the BT can choose a recovery branch.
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

	if (bDrawPathDebug && NavPathState.CachedPathPoints.Num() > 0)
	{
		for (int32 i = NavPathState.CurrentWaypointIndex; i < NavPathState.CachedPathPoints.Num(); i++)
		{
			DrawDebugSphere(GetWorld(), NavPathState.CachedPathPoints[i], 20.f, 8, FColor::Purple, false, 0.1f);
			const FVector LineStart = (i == NavPathState.CurrentWaypointIndex) ? PawnLoc : NavPathState.CachedPathPoints[i - 1];
			DrawDebugLine(GetWorld(), LineStart, NavPathState.CachedPathPoints[i], FColor::Purple, false, 0.1f, 0, 2.0f);
		}
	}

	FVector CommandTarget = FinalTarget;
	if (Drone)
	{
		if (NavPathState.CachedPathPoints.Num() > 0)
		{
			FDroneNavFollowUtils::AdvanceWaypointAlongPath(PawnLoc, NavPathState, FinalTarget, AcceptanceRadius);
		}

		float ActiveSpeedLimit = Drone->GetCommanderSpeedLimit();
		if (ActiveSpeedLimit < 1.f)
		{
			ActiveSpeedLimit = PathLookAheadDistance / FMath::Max(LookAheadTimeHorizon, 0.01f);
		}

		FDronePurePursuitParams PursuitParams;
		PursuitParams.PathLookAheadDistance = PathLookAheadDistance;
		PursuitParams.LookAheadTimeHorizon = LookAheadTimeHorizon;
		PursuitParams.PathLookAheadMaxDistance = PathLookAheadMaxDistance;
		PursuitParams.MaxCrossTrackError = MaxCrossTrackError;
		PursuitParams.SweepSphereRadius = BuildParams.SweepSphereRadius;

		bool bForceRebuild = false;
		if (NavPathState.CachedPathPoints.Num() > 1)
		{
			CommandTarget = FDroneNavFollowUtils::ComputePurePursuitCommand(
				GetWorld(), ControlledPawn, PawnLoc, NavPathState.CachedPathPoints, ActiveSpeedLimit, PursuitParams, &bForceRebuild);
			if (bForceRebuild)
			{
				NavPathState.LastPathCalculationTime = -999.f;
			}
		}

		bHasSafeCommandTarget = true;
		LastSafeCommandTarget = CommandTarget;
		Drone->SetCommanderTargetLocation(CommandTarget);
	}

	if (bDrawPathDebug)
	{
		DrawDebugSphere(GetWorld(), CommandTarget, 35.f, 10, FColor::Green, false, 0.1f);
	}

	if (IntermediateWaypointKey.SelectedKeyName != NAME_None)
	{
		BB->SetValueAsVector(IntermediateWaypointKey.SelectedKeyName, CommandTarget);
	}
}
