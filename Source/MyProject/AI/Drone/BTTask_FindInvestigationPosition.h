#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "BTTask_FindInvestigationPosition.generated.h"

UCLASS()
class MYPROJECT_API UBTTask_FindInvestigationPosition : public UBTTaskNode
{
	GENERATED_BODY()

public:
	UBTTask_FindInvestigationPosition();

protected:
	virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector LastKnownLocationKey;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector InvestigateTargetLocationKey;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector PredictedInvestigateLocationKey;

	UPROPERTY(EditAnywhere, Category = "Investigate")
	float SearchRadius = 800.f;

	UPROPERTY(EditAnywhere, Category = "Investigate")
	float MinHeightOffset = 150.f;

	UPROPERTY(EditAnywhere, Category = "Investigate")
	float MaxHeightOffset = 400.f;

	UPROPERTY(EditAnywhere, Category = "Investigate")
	float ForwardBiasDistance = 250.f;

	UPROPERTY(EditAnywhere, Category = "Debug")
	bool bDrawDebug = true;
};
