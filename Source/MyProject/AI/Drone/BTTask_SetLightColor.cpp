#include "BTTask_SetLightColor.h"
#include "AIController.h"
#include "MyProject/AI/Drone/DronePawn.h"

UBTTask_SetLightColor::UBTTask_SetLightColor()
{
	NodeName = "Set Light Color";
	bNotifyTick = false;
}

EBTNodeResult::Type UBTTask_SetLightColor::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
	AAIController* Controller = OwnerComp.GetAIOwner();
	if (!Controller)
	{
		return EBTNodeResult::Failed;
	}

	ADronePawn* Drone = Cast<ADronePawn>(Controller->GetPawn());
	if (!Drone)
	{
		return EBTNodeResult::Failed;
	}

	if (!Drone->BehaviorStateLight)
	{
		return EBTNodeResult::Failed;
	}

	if (!Drone->HasAuthority())
	{
		return EBTNodeResult::Failed;
	}

	Drone->SetBehaviorLightAppearance(LightColor, VolumetricScatteringIntensity);

	return EBTNodeResult::Succeeded;
}
