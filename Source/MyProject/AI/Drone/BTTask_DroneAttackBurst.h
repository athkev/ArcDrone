#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "BTTask_DroneAttackBurst.generated.h"

UCLASS()
class MYPROJECT_API UBTTask_DroneAttackBurst : public UBTTaskNode
{
	GENERATED_BODY()

public:
	UBTTask_DroneAttackBurst();

protected:
	virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;
	virtual void TickTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory, float DeltaSeconds) override;
	virtual EBTNodeResult::Type AbortTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	FBlackboardKeySelector TargetActorKey;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	FBlackboardKeySelector CanSeeTargetKey;

	/** If true, bCanSeeTarget must be true to begin the burst (after that, burst continues until weapon cycle ends). */
	UPROPERTY(EditAnywhere, Category = "Combat")
	bool bRequireVisibleTargetToStartBurst = true;

	/** For selector-style combat branches: fail immediately when burst cannot start so move branch can run. */
	UPROPERTY(EditAnywhere, Category = "Combat")
	bool bFailImmediatelyWhenCannotStart = true;

	/** If true, target must be within weapon MaxRange to begin burst. */
	UPROPERTY(EditAnywhere, Category = "Combat")
	bool bRequireTargetInWeaponRangeToStart = true;

	/** If blocked only by cooldown while target is valid/in-range, keep task alive and start firing when ready. */
	UPROPERTY(EditAnywhere, Category = "Combat")
	bool bWaitForCooldownWhenInRange = true;

	/** Enable detailed reason logs when the task fails early. */
	UPROPERTY(EditAnywhere, Category = "Debug")
	bool bLogDebug = true;

	/** Safety timeout to prevent BT deadlock if weapon phase never exits active. */
	UPROPERTY(EditAnywhere, Category = "Debug", meta = (ClampMin = "0.5", UIMin = "0.5"))
	float MaxAttackActiveSeconds = 8.f;

private:
	bool bAttackStarted = false;
	float AttackActiveElapsed = 0.f;
};

