#include "BTTask_StopMoving.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "AIController.h"
#include "MyProject/AI/Drone/DronePawn.h"

UBTTask_StopMoving::UBTTask_StopMoving()
{
	NodeName = "Stop Moving (Hover In Place)";
}

EBTNodeResult::Type UBTTask_StopMoving::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	APawn* ControlledPawn = OwnerComp.GetAIOwner() ? OwnerComp.GetAIOwner()->GetPawn() : nullptr;
	if (ADronePawn* Drone = Cast<ADronePawn>(ControlledPawn))
	{
		// Set the target exactly to the drone's current location to force a complete stop/hover
		FVector StopLoc = Drone->GetActorLocation();
		Drone->SetCommanderTargetLocation(StopLoc);
		Drone->SetCommanderLookAtVector(StopLoc);
		return EBTNodeResult::Succeeded;
	}

	return EBTNodeResult::Failed;
}
