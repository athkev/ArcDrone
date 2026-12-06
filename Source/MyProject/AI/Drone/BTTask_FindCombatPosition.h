#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "BTTask_FindCombatPosition.generated.h"

UCLASS()
class MYPROJECT_API UBTTask_FindCombatPosition : public UBTTaskNode
{
	GENERATED_BODY()

public:
	UBTTask_FindCombatPosition();

protected:
	virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector TargetActorKey;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector CombatTargetLocationKey;

	UPROPERTY(EditAnywhere, Category = "Combat")
	float MinRadius = 500.f;

	UPROPERTY(EditAnywhere, Category = "Combat")
	float MaxRadius = 1000.f;

	UPROPERTY(EditAnywhere, Category = "Combat")
	float MinHeightOffset = 150.f;

	UPROPERTY(EditAnywhere, Category = "Combat")
	float MaxHeightOffset = 400.f;

	/** Prefer positions that are closer to target than current drone distance (when possible). */
	UPROPERTY(EditAnywhere, Category = "Combat")
	bool bPreferCloserThanCurrentDistance = true;

	/** Minimum reduction required when preferring closer candidates. */
	UPROPERTY(EditAnywhere, Category = "Combat", meta = (ClampMin = "0.0", UIMin = "0.0"))
	float RequiredCloserDistance = 50.f;

	UPROPERTY(EditAnywhere, Category = "Debug")
	bool bDrawDebug = true;
};
