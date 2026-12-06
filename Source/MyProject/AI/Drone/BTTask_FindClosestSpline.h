#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "BTTask_FindClosestSpline.generated.h"

UCLASS()
class MYPROJECT_API UBTTask_FindClosestSpline : public UBTTaskNode
{
	GENERATED_BODY()

public:
	UBTTask_FindClosestSpline();

protected:
	virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	float SearchRadius = 3000.f;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector SplineActorKey;
};
