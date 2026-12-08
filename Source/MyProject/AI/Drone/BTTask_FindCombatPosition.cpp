#include "BTTask_FindCombatPosition.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_Object.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_Vector.h"
#include "AIController.h"
#include "NavigationSystem.h"
#include "NavigationPath.h"
#include "DrawDebugHelpers.h"
#include "DroneNavFollowUtils.h"

UBTTask_FindCombatPosition::UBTTask_FindCombatPosition()
{
	NodeName = "Find Combat Position";
	TargetActorKey.SelectedKeyName = TEXT("TargetActor");
	CombatTargetLocationKey.SelectedKeyName = TEXT("MoveTargetLocation");
	CombatTargetLocationKey.AddVectorFilter(this, GET_MEMBER_NAME_CHECKED(UBTTask_FindCombatPosition, CombatTargetLocationKey));
}

EBTNodeResult::Type UBTTask_FindCombatPosition::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	UBlackboardComponent* BB = OwnerComp.GetBlackboardComponent();
	APawn* ControlledPawn = OwnerComp.GetAIOwner() ? OwnerComp.GetAIOwner()->GetPawn() : nullptr;

	if (!BB || !ControlledPawn) return EBTNodeResult::Failed;

	AActor* TargetActor = Cast<AActor>(BB->GetValueAsObject(TargetActorKey.SelectedKeyName));
	if (!TargetActor) return EBTNodeResult::Failed;

	UNavigationSystemV1* NavSys = UNavigationSystemV1::GetCurrent(GetWorld());
	if (!NavSys) return EBTNodeResult::Failed;

	FVector PathStart = ControlledPawn->GetActorLocation();
	FNavLocation ProjectedStart;
	if (NavSys->ProjectPointToNavigation(PathStart, ProjectedStart, FVector(500.f, 500.f, 1000000.f)))
	{
		PathStart = ProjectedStart.Location;
	}

	FVector TargetLoc = TargetActor->GetActorLocation();
	const float CurrentDistToTarget2D = FVector::Dist2D(ControlledPawn->GetActorLocation(), TargetLoc);
	float EffectiveMaxRadius = MaxRadius;
	if (bPreferCloserThanCurrentDistance)
	{
		EffectiveMaxRadius = FMath::Min(MaxRadius, FMath::Max(MinRadius, CurrentDistToTarget2D - RequiredCloserDistance));
	}
	const bool bCanRequireCloser = bPreferCloserThanCurrentDistance && CurrentDistToTarget2D > (MinRadius + RequiredCloserDistance);

	// Try multiple times to find a valid spot
	for (int32 Attempt = 0; Attempt < 10; ++Attempt)
	{
		float R = FMath::RandRange(MinRadius, EffectiveMaxRadius);
		float Theta = FMath::RandRange(0.f, 2.f * PI);
		FVector SearchOrigin = TargetLoc + FVector(FMath::Cos(Theta) * R, FMath::Sin(Theta) * R, 0.f);

		if (bDrawDebug)
		{
			DrawDebugSphere(GetWorld(), SearchOrigin, 25.f, 12, FColor::Green, false, 5.0f);
		}
		FNavLocation ProjectedLocation;
		// Ensure the generated position is securely on the NavMesh
		if (NavSys->ProjectPointToNavigation(SearchOrigin, ProjectedLocation, FVector(500.f, 500.f, 1000000.0f)))
		{
			UNavigationPath* Path = NavSys->FindPathToLocationSynchronously(GetWorld(), PathStart, ProjectedLocation.Location);
			bool bPathValid = Path && Path->PathPoints.Num() > 1 && Path->IsValid() && !Path->IsPartial();

			if (!bPathValid)
			{
				// Fallback: Check if we can fly there directly over the disconnected NavMesh gap
				FHitResult FlyHit;
				const float EnvelopeRadius = FDroneNavFollowUtils::ResolvePawnEnvelopeRadiusCm(ControlledPawn);
				const FCollisionShape SphereShape = FCollisionShape::MakeSphere(EnvelopeRadius);
				FCollisionObjectQueryParams FlyObjParams;
				FCollisionQueryParams FlyParams;
				FDroneNavFollowUtils::BuildNavigationQueryParams(ControlledPawn, FlyObjParams, FlyParams);

				const bool bFlyBlocked = GetWorld()->SweepSingleByObjectType(
					FlyHit,
					PathStart,
					ProjectedLocation.Location,
					FQuat::Identity,
					FlyObjParams,
					SphereShape,
					FlyParams);

				if (bFlyBlocked)
				{
					UE_LOG(LogTemp, Warning, TEXT("BTTask: Path invalid and direct flight blocked"));
					continue;
				}
			}

			const float CandidateDistToTarget2D = FVector::Dist2D(ProjectedLocation.Location, TargetLoc);
			if (bCanRequireCloser && CandidateDistToTarget2D >= CurrentDistToTarget2D - RequiredCloserDistance)
			{
				UE_LOG(LogTemp, Warning, TEXT("BTTask: Candidate too far from target"));
				
				continue;
			}

			FVector TestPoint = ProjectedLocation.Location;
			// Elevate trace origin slightly to simulate typical drone hover height
			TestPoint.Z += 150.f; 

			FHitResult Hit;
			FCollisionQueryParams QueryParams;
			QueryParams.AddIgnoredActor(ControlledPawn);
			QueryParams.AddIgnoredActor(TargetActor);

			bool bHit = GetWorld()->LineTraceSingleByChannel(Hit, TestPoint, TargetActor->GetActorLocation(), ECC_Visibility, QueryParams);

			if (!bHit) // Clear Line of Sight!
			{
				float RandomHoverOffset = FMath::RandRange(MinHeightOffset, MaxHeightOffset);
				FVector HeightAdjustedLoc = ProjectedLocation.Location;
				HeightAdjustedLoc.Z = FMath::Max(ProjectedLocation.Location.Z + RandomHoverOffset, TargetLoc.Z + RandomHoverOffset);

				if (bDrawDebug)
				{
					DrawDebugSphere(GetWorld(), HeightAdjustedLoc, 50.f, 12, FColor::Red, false, 5.0f);
					DrawDebugLine(GetWorld(), HeightAdjustedLoc, TargetActor->GetActorLocation(), FColor::Red, false, 5.0f, 0, 2.0f);
				}

				BB->SetValueAsVector(CombatTargetLocationKey.SelectedKeyName, HeightAdjustedLoc);
				return EBTNodeResult::Succeeded;
			}
			else{
				UE_LOG(LogTemp, Warning, TEXT("BTTask: Line of Sight blocked"));

			}
		}
		else
		{
				UE_LOG(LogTemp, Warning, TEXT("BTTask: not on navmesh"));

		}
	}

	return EBTNodeResult::Failed;
}
