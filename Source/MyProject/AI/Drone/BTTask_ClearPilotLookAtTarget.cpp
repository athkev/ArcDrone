#include "BTTask_ClearPilotLookAtTarget.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "Kismet/GameplayStatics.h"
#include "AIController.h"
#include "MyProject/AI/Drone/DronePawn.h"

UBTTask_ClearPilotLookAtTarget::UBTTask_ClearPilotLookAtTarget()
{
	NodeName = "Clear Pilot LookAt Target";
}

EBTNodeResult::Type UBTTask_ClearPilotLookAtTarget::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	if (AAIController* AI = OwnerComp.GetAIOwner())
	{
		if (ADronePawn* Drone = Cast<ADronePawn>(AI->GetPawn()))
		{
			Drone->ClearCommanderLookAtTarget();
			return EBTNodeResult::Succeeded;
		}
	}

	return EBTNodeResult::Failed;
}
