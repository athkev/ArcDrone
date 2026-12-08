#include "BTTask_CombatChaseNavigate.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_Object.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_String.h"
#include "AIController.h"
#include "NavigationSystem.h"
#include "DrawDebugHelpers.h"
#include "MyProject/AI/Drone/DronePawn.h"
#include "MyProject/AI/Drone/DroneNavFollowUtils.h"

UBTTask_CombatChaseNavigate::UBTTask_CombatChaseNavigate()
{
	NodeName = "Combat Chase Navigate";
	bNotifyTick = true;
	bCreateNodeInstance = true;
	TargetActorKey.SelectedKeyName = TEXT("TargetActor");
	TargetActorKey.AddObjectFilter(this, GET_MEMBER_NAME_CHECKED(UBTTask_CombatChaseNavigate, TargetActorKey), AActor::StaticClass());
	NavRouteStatusKey.SelectedKeyName = TEXT("NavRouteStatus");
	NavRouteStatusKey.AddStringFilter(this, GET_MEMBER_NAME_CHECKED(UBTTask_CombatChaseNavigate, NavRouteStatusKey));
}

EBTNodeResult::Type UBTTask_CombatChaseNavigate::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	PathState = FDroneNavPathState();
	PathState.LastPathCalculationTime = -999.f;
	LastMode = ECombatChaseNavigateMode::Orbit;
	PreviousDist2D = -1.f;
	OrbitAngleRad = FMath::RandRange(0.f, 2.f * PI);
	OrbitStopTimer = 0.f;
	OrbitMoveTimer = OrbitStopIntervalSec;
	BlockedElapsedSec = 0.f;
	bOrbitStopped = false;
	return EBTNodeResult::InProgress;
}

EBTNodeResult::Type UBTTask_CombatChaseNavigate::AbortTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	PathState = FDroneNavPathState();
	BlockedElapsedSec = 0.f;

	if (AAIController* AI = OwnerComp.GetAIOwner())
	{
		if (ADronePawn* Drone = Cast<ADronePawn>(AI->GetPawn()))
		{
			const UPrimitiveComponent* Body = Drone->GetPhysicsBody();
			const FVector HoldLoc = Body ? Body->GetComponentLocation() : Drone->GetActorLocation();
			Drone->SetCommanderTargetLocation(HoldLoc);
			Drone->ClearCommanderLookAtTarget();
		}
	}

	return EBTNodeResult::Aborted;
}

ECombatChaseNavigateMode UBTTask_CombatChaseNavigate::ResolveMode(
	const FVector& PawnLoc,
	const FVector& TargetLoc,
	const FVector& TargetVel,
	float Dist2D,
	float DeltaSeconds) const
{
	const float RepelEnter = MinEngageDistance2D;
	const float RepelExit = MinEngageDistance2D + ModeHysteresisCm;
	const float ChaseEnter = ChaseMaxDistance2D;
	const float ChaseExit = ChaseMaxDistance2D - ModeHysteresisCm;

	if (LastMode == ECombatChaseNavigateMode::Repel)
	{
		if (Dist2D < RepelExit)
		{
			return ECombatChaseNavigateMode::Repel;
		}
	}
	else if (Dist2D < RepelEnter)
	{
		return ECombatChaseNavigateMode::Repel;
	}

	if (LastMode == ECombatChaseNavigateMode::Chase)
	{
		if (Dist2D > ChaseExit)
		{
			return ECombatChaseNavigateMode::Chase;
		}
	}
	else if (Dist2D > ChaseEnter)
	{
		return ECombatChaseNavigateMode::Chase;
	}

	if (bUseTargetVelocityForFlee && TargetVel.SizeSquared2D() > 1.f)
	{
		const FVector ToTarget = (TargetLoc - PawnLoc).GetSafeNormal2D();
		const FVector TargetVel2D(TargetVel.X, TargetVel.Y, 0.f);
		if (FVector::DotProduct(TargetVel2D.GetSafeNormal(), ToTarget) < -FleeApproachDotThreshold)
		{
			return ECombatChaseNavigateMode::Chase;
		}
	}

	if (PreviousDist2D > 0.f && DeltaSeconds > KINDA_SMALL_NUMBER)
	{
		const float DistRate = (Dist2D - PreviousDist2D) / DeltaSeconds;
		if (DistRate < -80.f)
		{
			return ECombatChaseNavigateMode::Chase;
		}
	}

	return ECombatChaseNavigateMode::Orbit;
}

FVector UBTTask_CombatChaseNavigate::PickGoalForMode(
	ECombatChaseNavigateMode Mode,
	const FVector& PawnLoc,
	const FVector& TargetLoc,
	const FVector& TargetVel,
	float Dist2D) const
{
	const FVector ToTarget2D = (TargetLoc - PawnLoc).GetSafeNormal2D();
	const FVector AwayFromTarget2D = -ToTarget2D;

	switch (Mode)
	{
	case ECombatChaseNavigateMode::Chase:
	{
		const float DesiredDist = FMath::Clamp(ChaseMaxDistance2D * 0.65f, MinEngageDistance2D + 200.f, ChaseMaxDistance2D - 100.f);
		FVector Intercept = TargetLoc + TargetVel * InterceptLeadTimeSec;
		if (Dist2D > DesiredDist)
		{
			Intercept -= ToTarget2D * (Dist2D - DesiredDist);
		}
		return Intercept;
	}
	case ECombatChaseNavigateMode::Repel:
	{
		const float PushDist = FMath::Max(MinEngageDistance2D + 150.f, MinEngageDistance2D - Dist2D + MinEngageDistance2D);
		return PawnLoc + AwayFromTarget2D * PushDist;
	}
	case ECombatChaseNavigateMode::Orbit:
	default:
	{
		const float MidRadius = (ChaseMaxDistance2D + MinEngageDistance2D) * 0.5f;
		const FVector Tangent(-ToTarget2D.Y, ToTarget2D.X, 0.f);
		const FVector OrbitOffset = (Tangent * FMath::Sin(OrbitAngleRad) + ToTarget2D * FMath::Cos(OrbitAngleRad)) * MidRadius;
		return TargetLoc + OrbitOffset;
	}
	}
}

FVector UBTTask_CombatChaseNavigate::ProjectGoalToNav(
	UWorld* World,
	UNavigationSystemV1* NavSys,
	APawn* ControlledPawn,
	AActor* TargetActor,
	const FVector& DesiredGoal,
	const FVector& TargetLoc) const
{
	FVector Goal = DesiredGoal;
	if (!NavSys)
	{
		return FDroneNavFollowUtils::ElevateNavPointAboveFloor(
			World, Goal, ControlledPawn, MinHeightOffset, MaxHeightOffset, TargetLoc);
	}

	FNavLocation Projected;
	if (NavSys->ProjectPointToNavigation(DesiredGoal, Projected, FVector(800.f, 800.f, 1000000.f)))
	{
		Goal = Projected.Location;
	}

	Goal = FDroneNavFollowUtils::ElevateNavPointAboveFloor(
		World, Goal, ControlledPawn, MinHeightOffset, MaxHeightOffset, TargetLoc);

	if (TargetActor)
	{
		FHitResult LosHit;
		FCollisionQueryParams LosParams;
		LosParams.AddIgnoredActor(ControlledPawn);
		LosParams.AddIgnoredActor(TargetActor);
		const FVector LosStart = Goal + FVector(0.f, 0.f, 80.f);
		if (World && World->LineTraceSingleByChannel(LosHit, LosStart, TargetActor->GetActorLocation(), ECC_Visibility, LosParams))
		{
			const FVector Side = FVector::CrossProduct(FVector::UpVector, (TargetLoc - Goal).GetSafeNormal2D()).GetSafeNormal();
			Goal += Side * 250.f;
			Goal = FDroneNavFollowUtils::ElevateNavPointAboveFloor(
				World, Goal, ControlledPawn, MinHeightOffset, MaxHeightOffset, TargetLoc);
		}
	}

	return Goal;
}

void UBTTask_CombatChaseNavigate::TickTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory, float DeltaSeconds)
{
	UBlackboardComponent* BB = OwnerComp.GetBlackboardComponent();
	APawn* ControlledPawn = OwnerComp.GetAIOwner() ? OwnerComp.GetAIOwner()->GetPawn() : nullptr;
	UWorld* World = GetWorld();

	if (!BB || !ControlledPawn || !World)
	{
		FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		return;
	}

	ADronePawn* Drone = Cast<ADronePawn>(ControlledPawn);
	if (!Drone)
	{
		FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		return;
	}

	const UPrimitiveComponent* PhysBody = Drone->GetPhysicsBody();
	const FVector PawnLoc = PhysBody ? PhysBody->GetComponentLocation() : ControlledPawn->GetActorLocation();

	AActor* TargetActor = Cast<AActor>(BB->GetValueAsObject(TargetActorKey.SelectedKeyName));
	if (!TargetActor || !IsValid(TargetActor) || TargetActor->IsActorBeingDestroyed())
	{
		Drone->SetCommanderTargetLocation(PawnLoc);
		Drone->ClearCommanderLookAtTarget();
		FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		return;
	}

	Drone->SetCommanderLookAtActor(TargetActor);

	const FVector TargetLoc = TargetActor->GetActorLocation();
	const FVector TargetVel = TargetActor->GetVelocity();
	const float Dist2D = FVector::Dist2D(PawnLoc, TargetLoc);

	const ECombatChaseNavigateMode Mode = ResolveMode(PawnLoc, TargetLoc, TargetVel, Dist2D, DeltaSeconds);
	LastMode = Mode;
	PreviousDist2D = Dist2D;

	if (Mode == ECombatChaseNavigateMode::Orbit)
	{
		OrbitMoveTimer += DeltaSeconds;
		if (!bOrbitStopped && OrbitMoveTimer >= OrbitStopIntervalSec)
		{
			bOrbitStopped = true;
			OrbitStopTimer = 0.f;
		}
		if (bOrbitStopped)
		{
			OrbitStopTimer += DeltaSeconds;
			if (OrbitStopTimer >= OrbitStopDurationSec)
			{
				bOrbitStopped = false;
				OrbitMoveTimer = 0.f;
			}
		}
		else
		{
			OrbitAngleRad += FMath::DegreesToRadians(OrbitWanderAngleDegPerSec) * DeltaSeconds;
		}
	}
	else
	{
		bOrbitStopped = false;
		OrbitMoveTimer = 0.f;
	}

	FVector DesiredGoal = PickGoalForMode(Mode, PawnLoc, TargetLoc, TargetVel, Dist2D);
	if (Mode == ECombatChaseNavigateMode::Orbit && bOrbitStopped)
	{
		DesiredGoal = PawnLoc;
	}

	UNavigationSystemV1* NavSys = UNavigationSystemV1::GetCurrent(World);
	const FVector FinalGoal = ProjectGoalToNav(World, NavSys, ControlledPawn, TargetActor, DesiredGoal, TargetLoc);

	const float EnvelopeRadius = FDroneNavFollowUtils::ResolvePawnEnvelopeRadiusCm(ControlledPawn);
	const float CurrentTime = World->GetTimeSeconds();
	FDroneNavPathBuildParams BuildParams;
	BuildParams.PathRebuildInterval = PathRebuildInterval;
	BuildParams.AcceptanceRadius = AcceptanceRadius;
	BuildParams.SweepSphereRadius = EnvelopeRadius;

	const EDroneNavPathResult NavResult = FDroneNavFollowUtils::RebuildPathIfStale(
		World, NavSys, ControlledPawn, PawnLoc, FinalGoal, CurrentTime, PathState, BuildParams);

	if (NavRouteStatusKey.SelectedKeyName != NAME_None)
	{
		BB->SetValueAsString(NavRouteStatusKey.SelectedKeyName, FDroneNavFollowUtils::NavResultToString(NavResult));
	}

	if (NavResult == EDroneNavPathResult::BlockedNoSafePath
		|| NavResult == EDroneNavPathResult::NavigationUnavailable
		|| NavResult == EDroneNavPathResult::InvalidInput)
	{
		Drone->SetCommanderTargetLocation(PawnLoc);
		BlockedElapsedSec += DeltaSeconds;
		if (BlockedElapsedSec >= BlockedGraceSeconds)
		{
			FinishLatentTask(OwnerComp, EBTNodeResult::Failed);
		}
		return;
	}

	BlockedElapsedSec = 0.f;

	bool bForceRebuild = false;
	FDronePurePursuitParams PursuitParams;
	PursuitParams.PathLookAheadDistance = PathLookAheadDistance;
	PursuitParams.LookAheadTimeHorizon = LookAheadTimeHorizon;
	PursuitParams.PathLookAheadMaxDistance = PathLookAheadMaxDistance;
	PursuitParams.MaxCrossTrackError = MaxCrossTrackError;
	PursuitParams.SweepSphereRadius = EnvelopeRadius;

	float ActiveSpeedLimit = Drone->GetCommanderSpeedLimit();
	if (ActiveSpeedLimit < 1.f)
	{
		ActiveSpeedLimit = PathLookAheadDistance / FMath::Max(LookAheadTimeHorizon, 0.01f);
	}

	const FVector CommandTarget = FDroneNavFollowUtils::ComputePurePursuitCommand(
		World, ControlledPawn, PawnLoc, PathState.CachedPathPoints, ActiveSpeedLimit, PursuitParams, &bForceRebuild);

	if (bForceRebuild)
	{
		PathState.LastPathCalculationTime = -999.f;
	}

	Drone->SetCommanderTargetLocation(CommandTarget);

	if (bDrawDebug)
	{
		const FColor ModeColor =
			Mode == ECombatChaseNavigateMode::Chase ? FColor::Red :
			Mode == ECombatChaseNavigateMode::Repel ? FColor::Orange : FColor::Cyan;
		DrawDebugSphere(World, FinalGoal, 45.f, 10, ModeColor, false, 0.1f);
		DrawDebugSphere(World, CommandTarget, 30.f, 8, FColor::Green, false, 0.1f);
		DrawDebugLine(World, PawnLoc, CommandTarget, FColor::Green, false, 0.1f, 0, 2.f);
	}
}
