#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "BTTask_SetSpeedLimit.generated.h"

/**
 * One-shot BT task that sets (or clears) the drone's soft speed cap.
 *
 * Usage:
 *   - Place as the first node in a Parallel Selector (or as a Sequence prefix)
 *     alongside your movement task (FollowNavPath, FollowPatrolSpline, etc.).
 *   - Set SpeedLimitCmSec = 400 for slow patrol, 1200 for combat pursuit.
 *   - Set bClearLimit = true on the corresponding "exit" state to lift the cap.
 *
 * The cap is physically enforced as a counter-force in DroneMovementComponent —
 * the neural net receives natural deceleration feedback rather than a hard clamp.
 */
UCLASS()
class MYPROJECT_API UBTTask_SetSpeedLimit : public UBTTaskNode
{
    GENERATED_BODY()

public:
    UBTTask_SetSpeedLimit();

    virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;

    /** Target speed cap in cm/s. Ignored when bClearLimit is true. */
    UPROPERTY(EditAnywhere, Category = "Speed Limit", meta = (ClampMin = "0.0"))
    float SpeedLimitCmSec = 600.f;

    /** When true, removes any previously imposed speed cap instead of setting a new one. */
    UPROPERTY(EditAnywhere, Category = "Speed Limit")
    bool bClearLimit = false;
};
