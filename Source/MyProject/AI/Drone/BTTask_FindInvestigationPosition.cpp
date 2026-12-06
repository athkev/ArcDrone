#include "BTTask_FindInvestigationPosition.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_Vector.h"
#include "AIController.h"
#include "NavigationSystem.h"
#include "NavigationPath.h"
#include "DrawDebugHelpers.h"

UBTTask_FindInvestigationPosition::UBTTask_FindInvestigationPosition()
{
	NodeName = "Find Investigation Position";
	LastKnownLocationKey.SelectedKeyName = TEXT("LastKnownLocation");
	PredictedInvestigateLocationKey.SelectedKeyName = TEXT("PredictedInvestigateLocation");
	InvestigateTargetLocationKey.SelectedKeyName = TEXT("MoveTargetLocation");
	LastKnownLocationKey.AddVectorFilter(this, GET_MEMBER_NAME_CHECKED(UBTTask_FindInvestigationPosition, LastKnownLocationKey));
	PredictedInvestigateLocationKey.AddVectorFilter(this, GET_MEMBER_NAME_CHECKED(UBTTask_FindInvestigationPosition, PredictedInvestigateLocationKey));
	InvestigateTargetLocationKey.AddVectorFilter(this, GET_MEMBER_NAME_CHECKED(UBTTask_FindInvestigationPosition, InvestigateTargetLocationKey));
}

EBTNodeResult::Type UBTTask_FindInvestigationPosition::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	UBlackboardComponent* BB = OwnerComp.GetBlackboardComponent();
	APawn* ControlledPawn = OwnerComp.GetAIOwner() ? OwnerComp.GetAIOwner()->GetPawn() : nullptr;

	if (!BB || !ControlledPawn) return EBTNodeResult::Failed;

	FVector LastKnownLoc = BB->GetValueAsVector(LastKnownLocationKey.SelectedKeyName);
	FVector PredictedLoc = BB->GetValueAsVector(PredictedInvestigateLocationKey.SelectedKeyName);
	const bool bUsePredictedLoc = !PredictedLoc.IsNearlyZero();
	const FVector SearchCenter = bUsePredictedLoc ? PredictedLoc : LastKnownLoc;

	UNavigationSystemV1* NavSys = UNavigationSystemV1::GetCurrent(GetWorld());
	if (!NavSys) return EBTNodeResult::Failed;

	FVector PathStart = ControlledPawn->GetActorLocation();
	FNavLocation ProjectedStart;
	if (NavSys->ProjectPointToNavigation(PathStart, ProjectedStart, FVector(500.f, 500.f, 2000.f)))
	{
		PathStart = ProjectedStart.Location;
	}

	// Try multiple times to find a vantage point that can view the last known location
	for (int32 Attempt = 0; Attempt < 10; ++Attempt)
	{
		float R = FMath::RandRange(200.f, SearchRadius);
		float Theta = FMath::RandRange(0.f, 2.f * PI);
		FVector SearchOrigin = SearchCenter + FVector(FMath::Cos(Theta) * R, FMath::Sin(Theta) * R, 0.f);
		if (bUsePredictedLoc)
		{
			const FVector ForwardBias = (PredictedLoc - LastKnownLoc).GetSafeNormal() * ForwardBiasDistance;
			SearchOrigin += ForwardBias;
		}

		FNavLocation ProjectedLocation;
		// Ensure the generated position is securely on the NavMesh
		if (NavSys->ProjectPointToNavigation(SearchOrigin, ProjectedLocation, FVector(500.f, 500.f, 50000.f)))
		{
			UNavigationPath* Path = NavSys->FindPathToLocationSynchronously(GetWorld(), PathStart, ProjectedLocation.Location);
			if (!Path || !Path->IsValid() || Path->IsPartial())
			{
				continue;
			}

			FVector TestPoint = ProjectedLocation.Location;
			TestPoint.Z += 150.f; // Drone typical height offset

			FHitResult Hit;
			FCollisionQueryParams QueryParams;
			QueryParams.AddIgnoredActor(ControlledPawn);

			bool bHit = GetWorld()->LineTraceSingleByChannel(Hit, TestPoint, SearchCenter, ECC_Visibility, QueryParams);

			if (!bHit || (bHit && FVector::Dist(Hit.ImpactPoint, SearchCenter) < 100.f))
			{
				float RandomHoverOffset = FMath::RandRange(MinHeightOffset, MaxHeightOffset);
				FVector HeightAdjustedLoc = ProjectedLocation.Location;
				HeightAdjustedLoc.Z = FMath::Max(ProjectedLocation.Location.Z + RandomHoverOffset, SearchCenter.Z + RandomHoverOffset);

				if (bDrawDebug)
				{
					DrawDebugSphere(GetWorld(), HeightAdjustedLoc, 50.f, 12, FColor::Cyan, false, 3.0f);
					DrawDebugLine(GetWorld(), HeightAdjustedLoc, SearchCenter, FColor::Cyan, false, 3.0f, 0, 2.0f);
				}

				BB->SetValueAsVector(InvestigateTargetLocationKey.SelectedKeyName, HeightAdjustedLoc);
				return EBTNodeResult::Succeeded;
			}
		}
	}

	// Fallback to random point around last seen location if exact LOS cannot be cleanly found
	FNavLocation FallbackLoc;
	if (NavSys->GetRandomReachablePointInRadius(SearchCenter, SearchRadius, FallbackLoc))
	{
		UNavigationPath* Path = NavSys->FindPathToLocationSynchronously(GetWorld(), PathStart, FallbackLoc.Location);
		if (Path && Path->IsValid() && !Path->IsPartial())
		{
			float RandomHoverOffset = FMath::RandRange(MinHeightOffset, MaxHeightOffset);
			FVector HeightAdjustedLoc = FallbackLoc.Location;
			HeightAdjustedLoc.Z = FMath::Max(FallbackLoc.Location.Z + RandomHoverOffset, SearchCenter.Z + RandomHoverOffset);

			if (bDrawDebug)
			{
				DrawDebugSphere(GetWorld(), HeightAdjustedLoc, 50.f, 12, FColor::Orange, false, 3.0f);
			}
			BB->SetValueAsVector(InvestigateTargetLocationKey.SelectedKeyName, HeightAdjustedLoc);
			return EBTNodeResult::Succeeded;
		}
	}

	return EBTNodeResult::Failed;
}
