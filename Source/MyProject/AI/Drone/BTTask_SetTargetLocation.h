#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "BTTask_SetTargetLocation.generated.h"

UCLASS()
class MYPROJECT_API UBTTask_SetTargetLocation : public UBTTaskNode
{
    GENERATED_BODY()

public:
    UBTTask_SetTargetLocation();

    virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;

    /** Blackboard key containing the new target location */
    UPROPERTY(EditAnywhere, Category="Blackboard")
    struct FBlackboardKeySelector TargetKey;

    /** Optional bool key to trigger pilot reset when target updates */
    UPROPERTY(EditAnywhere, Category="Blackboard")
    struct FBlackboardKeySelector ResetPilotKey;
};