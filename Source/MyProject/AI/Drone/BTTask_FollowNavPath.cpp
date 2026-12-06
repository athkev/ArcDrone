#include "BTTask_FollowNavPath.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_Vector.h"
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
}

EBTNodeResult::Type UBTTask_FollowNavPath::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	NavPathState = FDroneNavPathState();
	NavPathState.LastPathCalculationTime = -999.f;
	bHasInterpolatedTarget = false;
	InterpolatedTargetLocation = FVector::ZeroVector;
	ArrivalHoldTimer = 0.f;
	return EBTNodeResult::InProgress;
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

	const FVector PawnLoc = ControlledPawn->GetActorLocation();
	const FVector FinalTarget = BB->GetValueAsVector(FinalTargetLocationKey.SelectedKeyName);

	if (FVector::Dist(PawnLoc, FinalTarget) <= AcceptanceRadius)
	{
		if (!bRequirePilotStabilizedArrival)
		{
			FinishLatentTask(OwnerComp, EBTNodeResult::Succeeded);
			return;
		}

		const float Speed = ControlledPawn->GetVelocity().Size();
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
	if (!NavSys)
	{
		FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		return;
	}

	const float CurrentTime = GetWorld()->GetTimeSeconds();
	FDroneNavPathBuildParams BuildParams;
	BuildParams.PathRebuildInterval = PathRebuildInterval;
	BuildParams.AcceptanceRadius = AcceptanceRadius;

	FDroneNavFollowUtils::RebuildPathIfStale(
		GetWorld(), NavSys, ControlledPawn, PawnLoc, FinalTarget, CurrentTime, NavPathState, BuildParams);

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
	if (ADronePawn* Drone = Cast<ADronePawn>(ControlledPawn))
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
