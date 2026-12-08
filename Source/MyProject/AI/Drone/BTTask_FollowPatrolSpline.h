#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "DroneNavFollowUtils.h"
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
	virtual EBTNodeResult::Type AbortTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	float AcceptanceRadius = 200.f;

	/** Grace seconds to hold hover before failing if blocked with no NavMesh route. */
	UPROPERTY(EditAnywhere, Category = "Navigation", meta = (ClampMin = "0.0"))
	float BlockedGraceSeconds = 0.5f;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	bool bClearLookAtOnAbort = true;

	/** Speed (cm/s) at which the commanded patrol target advances along the spline. */
	UPROPERTY(EditAnywhere, Category = "Navigation", meta = (ClampMin = "10.0", UIMin = "10.0"))
	float SplineTargetSpeed = 600.f;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector SplineActorKey;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector SplineIndexKey;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector TargetLocationKey;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector NavRouteStatusKey;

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
	FDroneNavPathState NavPathState;
	float BlockedElapsedSec = 0.f;
	bool bHasInterpolatedTarget = false;
	FVector InterpolatedTargetLocation = FVector::ZeroVector;
};
