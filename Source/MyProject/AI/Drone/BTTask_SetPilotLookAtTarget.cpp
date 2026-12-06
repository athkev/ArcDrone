#include "BTTask_SetPilotLookAtTarget.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "BehaviorTree/Blackboard/BlackboardKeyType_Object.h"
#include "AIController.h"
#include "MyProject/AI/Drone/DronePawn.h"

UBTTask_SetPilotLookAtTarget::UBTTask_SetPilotLookAtTarget()
{
    NodeName = "Set Pilot Look At Target";
}

EBTNodeResult::Type UBTTask_SetPilotLookAtTarget::ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory)
{
    UBlackboardComponent* BB = OwnerComp.GetBlackboardComponent();
    if (!BB) return EBTNodeResult::Failed;

    if (AAIController* AI = OwnerComp.GetAIOwner())
    {
        if (ADronePawn* Drone = Cast<ADronePawn>(AI->GetPawn()))
        {
            AActor* TargetActor = Cast<AActor>(BB->GetValueAsObject(LookAtKey.SelectedKeyName));
            if (TargetActor)
            {
                Drone->SetCommanderLookAtActor(TargetActor);
            }
            else
            {
                FVector LookAtLoc = BB->GetValueAsVector(LookAtKey.SelectedKeyName);
                Drone->SetCommanderLookAtVector(LookAtLoc);
            }
            return EBTNodeResult::Succeeded;
        }
    }

    return EBTNodeResult::Failed;
}
