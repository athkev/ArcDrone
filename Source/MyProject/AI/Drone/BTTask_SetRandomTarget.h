#pragma once
#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "BTTask_SetRandomTarget.generated.h"

UCLASS()
class MYPROJECT_API UBTTask_SetRandomTarget : public UBTTaskNode
{
    GENERATED_BODY()

public:
    UBTTask_SetRandomTarget();
    virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;

    UPROPERTY(EditAnywhere, Category="Navigation")
    float AcceptanceRadius = 200.f;

    UPROPERTY(EditAnywhere, Category="Blackboard")
    struct FBlackboardKeySelector TargetKey;

    UPROPERTY(EditAnywhere, Category="Blackboard")
    float Radius = 1500.f;

    UPROPERTY(EditAnywhere, Category="Navigation")
    float HoverHeight = 400.f;

    UPROPERTY(EditAnywhere, Category="Navigation")
    bool bDrawDebug = true;
};
