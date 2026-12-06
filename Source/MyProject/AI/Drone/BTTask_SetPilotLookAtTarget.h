#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "BTTask_SetPilotLookAtTarget.generated.h"

UCLASS()
class MYPROJECT_API UBTTask_SetPilotLookAtTarget : public UBTTaskNode
{
    GENERATED_BODY()

public:
    UBTTask_SetPilotLookAtTarget();

    virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;

    /** Blackboard key containing the Look-At world location */
    UPROPERTY(EditAnywhere, Category="Blackboard")
    struct FBlackboardKeySelector LookAtKey;
};
