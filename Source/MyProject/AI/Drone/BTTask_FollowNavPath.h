#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "DroneNavFollowUtils.h"
#include "BTTask_FollowNavPath.generated.h"

UCLASS()
class MYPROJECT_API UBTTask_FollowNavPath : public UBTTaskNode
{
	GENERATED_BODY()

public:
	UBTTask_FollowNavPath();

protected:
	virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;
	virtual void TickTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory, float DeltaSeconds) override;
	virtual EBTNodeResult::Type AbortTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	float AcceptanceRadius = 200.f;

	/** Seconds to safely hover/hold before failing the task when a route is BlockedNoSafePath. */
	UPROPERTY(EditAnywhere, Category = "Navigation", meta = (ClampMin = "0.0"))
	float BlockedGraceSeconds = 0.5f;

	/** When true, holds current location on task abort so stale move targets do not persist. */
	UPROPERTY(EditAnywhere, Category = "Navigation")
	bool bHoldCurrentPositionOnAbort = true;

	/** If enabled, require brief low-speed stabilization near target before task succeeds. */
	UPROPERTY(EditAnywhere, Category = "Navigation|PilotAlignment")
	bool bRequirePilotStabilizedArrival = true;

	/** Required continuous hold time in seconds for stabilized arrival. */
	UPROPERTY(EditAnywhere, Category = "Navigation|PilotAlignment", meta=(ClampMin="0.0"))
	float StabilizedHoldTime = 0.4f;

	/** Max speed (cm/s) allowed while counting stabilized hold time. */
	UPROPERTY(EditAnywhere, Category = "Navigation|PilotAlignment", meta=(ClampMin="10.0"))
	float StabilizedMaxSpeed = 260.f;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector FinalTargetLocationKey;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector IntermediateWaypointKey;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector NavRouteStatusKey;

	UPROPERTY(EditAnywhere, Category = "Debug")
	bool bDrawPathDebug = false;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	float PathRebuildInterval = 1.5f;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	float FallbackInterpolationSpeed = 800.f;

	/** If move-target gets too far ahead of drone, slow commanded target so the pawn can catch up. */
	UPROPERTY(EditAnywhere, Category = "Navigation")
	bool bUseCatchupAwareMoveTargetSpeed = true;

	UPROPERTY(EditAnywhere, Category = "Navigation", meta = (ClampMin = "1.0", UIMin = "1.0"))
	float CatchupDistanceMultiplier = 1.5f;

	UPROPERTY(EditAnywhere, Category = "Navigation", meta = (ClampMin = "0.1", ClampMax = "1.0", UIMin = "0.1", UIMax = "1.0"))
	float MinCommandSpeedRatioWhenLagging = 0.35f;

	/** Minimum / baseline Pure Pursuit carrot distance (cm) — used as the floor when
	 *  the computed speed-scaled look-ahead would be shorter than this. */
	UPROPERTY(EditAnywhere, Category = "Navigation")
	float PathLookAheadDistance = 400.f;

	/** Seconds ahead the carrot is placed, scaled by the drone's active commander speed limit.
	 *  Dynamic look-ahead = SpeedLimit x LookAheadTimeHorizon.
	 *  At 1200 cm/s and 0.6s horizon the carrot lives 720 cm ahead.
	 *  Match this to PathLookAheadTimeHorizon in DroneConfig for training/inference parity. */
	UPROPERTY(EditAnywhere, Category = "Navigation", meta = (ClampMin = "0.1", ClampMax = "3.0"))
	float LookAheadTimeHorizon = 0.6f;

	/** Upper cap (cm) so the carrot never jumps through thin walls at very high speeds. */
	UPROPERTY(EditAnywhere, Category = "Navigation")
	float PathLookAheadMaxDistance = 1500.f;

	/** Scalar applied to look-ahead distance when navigating sharp corners. */
	UPROPERTY(EditAnywhere, Category = "Navigation")
	float CornerLookAheadScalar = 0.5f;

	/** Maximum allowed cross-track error (cm) before the path is immediately rebuilt. */
	UPROPERTY(EditAnywhere, Category = "Navigation")
	float MaxCrossTrackError = 300.f;

private:
	FDroneNavPathState NavPathState;
	bool bHasInterpolatedTarget = false;
	FVector InterpolatedTargetLocation = FVector::ZeroVector;
	float ArrivalHoldTimer = 0.f;
	float BlockedElapsedSec = 0.f;
	bool bHasSafeCommandTarget = false;
	FVector LastSafeCommandTarget = FVector::ZeroVector;
};
