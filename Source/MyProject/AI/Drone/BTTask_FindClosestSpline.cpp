#include "BTTask_FindClosestSpline.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "AIController.h"
#include "Components/SplineComponent.h"
#include "Kismet/GameplayStatics.h"

UBTTask_FindClosestSpline::UBTTask_FindClosestSpline()
{
	NodeName = "Find Closest Patrol Spline";
}

EBTNodeResult::Type UBTTask_FindClosestSpline::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	UBlackboardComponent* BB = OwnerComp.GetBlackboardComponent();
	APawn* ControlledPawn = OwnerComp.GetAIOwner() ? OwnerComp.GetAIOwner()->GetPawn() : nullptr;

	if (!BB || !ControlledPawn) return EBTNodeResult::Failed;

	TArray<AActor*> Actors;
	UGameplayStatics::GetAllActorsWithTag(GetWorld(), FName("PatrolRoute"), Actors);

	AActor* ClosestActor = nullptr;	
	float ClosestDistSq = MAX_FLT;

	FVector PawnLoc = ControlledPawn->GetActorLocation();

	for (AActor* Actor : Actors)
	{
		if (Actor->FindComponentByClass<USplineComponent>())
		{
			float DistSq = FVector::DistSquared(Actor->GetActorLocation(), PawnLoc);
			if (DistSq <= FMath::Square(SearchRadius) && DistSq < ClosestDistSq)
			{
				ClosestDistSq = DistSq;
				ClosestActor = Actor;
			}
		}
	}

	if (ClosestActor)
	{
		BB->SetValueAsObject(SplineActorKey.SelectedKeyName, ClosestActor);
		return EBTNodeResult::Succeeded;
	}

	return EBTNodeResult::Failed; // Allows BT fallback to SetRandomTarget
}
