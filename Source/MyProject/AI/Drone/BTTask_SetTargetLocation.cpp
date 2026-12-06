#include "BTTask_SetTargetLocation.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "AIController.h"
#include "MyProject/AI/Drone/DronePawn.h"

UBTTask_SetTargetLocation::UBTTask_SetTargetLocation()
{
    NodeName = "Set Target Location";
}

EBTNodeResult::Type UBTTask_SetTargetLocation::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
    UBlackboardComponent* BB = OwnerComp.GetBlackboardComponent();
    if (!BB) return EBTNodeResult::Failed;

    FVector Loc = BB->GetValueAsVector(TargetKey.SelectedKeyName);

    if (AAIController* AI = OwnerComp.GetAIOwner())
    {
        if (ADronePawn* Drone = Cast<ADronePawn>(AI->GetPawn()))
        {
            Drone->SetCommanderTargetLocation(Loc);
            return EBTNodeResult::Succeeded;
        }
    }

    return EBTNodeResult::Failed;
}