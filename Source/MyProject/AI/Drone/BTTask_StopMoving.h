#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "BTTask_StopMoving.generated.h"

UCLASS()
class MYPROJECT_API UBTTask_StopMoving : public UBTTaskNode
{
	GENERATED_BODY()

public:
	UBTTask_StopMoving();

protected:
	virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;
};
