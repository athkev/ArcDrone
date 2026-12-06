#include "BTTask_SetSpeedLimit.h"
#include "AIController.h"
#include "MyProject/AI/Drone/DronePawn.h"

UBTTask_SetSpeedLimit::UBTTask_SetSpeedLimit()
{
    NodeName = "Set Speed Limit";
    // This task completes in a single frame; no tick needed.
    bNotifyTick = false;
}

EBTNodeResult::Type UBTTask_SetSpeedLimit::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
    AAIController* Controller = OwnerComp.GetAIOwner();
    if (!Controller) return EBTNodeResult::Failed;

    ADronePawn* Drone = Cast<ADronePawn>(Controller->GetPawn());
    if (!Drone) return EBTNodeResult::Failed;

    if (bClearLimit)
    {
        Drone->ClearCommanderSpeedLimit();
    }
    else
    {
        Drone->SetCommanderSpeedLimit(SpeedLimitCmSec);
    }

    return EBTNodeResult::Succeeded;
}
