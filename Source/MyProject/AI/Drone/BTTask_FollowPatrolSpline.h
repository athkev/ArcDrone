#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "BTTask_FollowPatrolSpline.generated.h"

UCLASS()
class MYPROJECT_API UBTTask_FollowPatrolSpline : public UBTTaskNode
{
	GENERATED_BODY()

public:
	UBTTask_FollowPatrolSpline();

protected:
	virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;
	virtual void TickTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory, float DeltaSeconds) override;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	float AcceptanceRadius = 200.f;

	/** Speed (cm/s) at which the commanded patrol target advances along the spline. */
	UPROPERTY(EditAnywhere, Category = "Navigation", meta = (ClampMin = "10.0", UIMin = "10.0"))
	float SplineTargetSpeed = 600.f;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector SplineActorKey;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector SplineIndexKey;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector TargetLocationKey;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	float PathRebuildInterval = 1.5f;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	float FallbackInterpolationSpeed = 800.f;

	/** If enabled, spline target only advances after drone gets close to current commanded spline point. */
	UPROPERTY(EditAnywhere, Category = "Navigation")
	bool bAdvanceSplineWhenCaughtUp = true;

	UPROPERTY(EditAnywhere, Category = "Navigation", meta = (ClampMin = "1.0", UIMin = "1.0"))
	float CatchupDistanceMultiplier = 1.5f;

	UPROPERTY(EditAnywhere, Category = "Debug")
	bool bDrawPathDebug = false;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	float PathLookAheadDistance = 400.f;

private:
	/** Distance traveled by the commanded target along the active spline. */
	float CurrentSplineDistance = 0.f;
	TArray<FVector> CachedPathPoints;
	int32 CurrentWaypointIndex = 0;
	float LastPathCalculationTime = -999.f;
	bool bHasInterpolatedTarget = false;
	FVector InterpolatedTargetLocation = FVector::ZeroVector;
};
