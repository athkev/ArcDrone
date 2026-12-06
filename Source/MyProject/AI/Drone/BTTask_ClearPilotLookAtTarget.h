#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "BTTask_ClearPilotLookAtTarget.generated.h"

UCLASS()
class MYPROJECT_API UBTTask_ClearPilotLookAtTarget : public UBTTaskNode
{
	GENERATED_BODY()

public:
	UBTTask_ClearPilotLookAtTarget();

protected:
	virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;
};
