#pragma once

#include "CoreMinimal.h"
#include "BehaviorTree/BTTaskNode.h"
#include "DroneNavFollowUtils.h"
#include "BTTask_CombatChaseNavigate.generated.h"

UENUM()
enum class ECombatChaseNavigateMode : uint8
{
	Chase,
	Orbit,
	Repel
};

UCLASS()
class MYPROJECT_API UBTTask_CombatChaseNavigate : public UBTTaskNode
{
	GENERATED_BODY()

public:
	UBTTask_CombatChaseNavigate();

protected:
	virtual EBTNodeResult::Type ExecuteTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;
	virtual void TickTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory, float DeltaSeconds) override;
	virtual EBTNodeResult::Type AbortTask(UBehaviorTreeComponent& OwnerComp, uint8* NodeMemory) override;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector TargetActorKey;

	UPROPERTY(EditAnywhere, Category = "Blackboard")
	struct FBlackboardKeySelector NavRouteStatusKey;

	UPROPERTY(EditAnywhere, Category = "Combat|Range", meta = (ClampMin = "100"))
	float ChaseMaxDistance2D = 2000.f;

	UPROPERTY(EditAnywhere, Category = "Combat|Range", meta = (ClampMin = "100"))
	float MinEngageDistance2D = 600.f;

	/** Hysteresis band (cm) around ChaseMaxDistance2D and MinEngageDistance2D to prevent mode oscillation. */
	UPROPERTY(EditAnywhere, Category = "Combat|Range", meta = (ClampMin = "0"))
	float ModeHysteresisCm = 75.f;

	UPROPERTY(EditAnywhere, Category = "Navigation", meta = (ClampMin = "0.0"))
	float BlockedGraceSeconds = 0.5f;

	UPROPERTY(EditAnywhere, Category = "Combat|Chase")
	float InterceptLeadTimeSec = 0.75f;

	UPROPERTY(EditAnywhere, Category = "Combat|Chase")
	bool bUseTargetVelocityForFlee = true;

	UPROPERTY(EditAnywhere, Category = "Combat|Chase")
	float FleeApproachDotThreshold = 0.15f;

	UPROPERTY(EditAnywhere, Category = "Combat|Orbit")
	float OrbitWanderAngleDegPerSec = 35.f;

	UPROPERTY(EditAnywhere, Category = "Combat|Orbit")
	float OrbitStopIntervalSec = 4.f;

	UPROPERTY(EditAnywhere, Category = "Combat|Orbit")
	float OrbitStopDurationSec = 1.2f;

	UPROPERTY(EditAnywhere, Category = "Combat|Height")
	float MinHeightOffset = 150.f;

	UPROPERTY(EditAnywhere, Category = "Combat|Height")
	float MaxHeightOffset = 400.f;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	float PathRebuildInterval = 1.5f;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	float AcceptanceRadius = 200.f;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	float PathLookAheadDistance = 400.f;

	UPROPERTY(EditAnywhere, Category = "Navigation", meta = (ClampMin = "0.1"))
	float LookAheadTimeHorizon = 0.6f;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	float PathLookAheadMaxDistance = 1500.f;

	UPROPERTY(EditAnywhere, Category = "Navigation")
	float MaxCrossTrackError = 300.f;

	UPROPERTY(EditAnywhere, Category = "Debug")
	bool bDrawDebug = false;

private:
	ECombatChaseNavigateMode ResolveMode(
		const FVector& PawnLoc,
		const FVector& TargetLoc,
		const FVector& TargetVel,
		float Dist2D,
		float DeltaSeconds) const;

	FVector PickGoalForMode(
		ECombatChaseNavigateMode Mode,
		const FVector& PawnLoc,
		const FVector& TargetLoc,
		const FVector& TargetVel,
		float Dist2D) const;

	FVector ProjectGoalToNav(
		UWorld* World,
		UNavigationSystemV1* NavSys,
		APawn* ControlledPawn,
		AActor* TargetActor,
		const FVector& DesiredGoal,
		const FVector& TargetLoc) const;

	FDroneNavPathState PathState;
	ECombatChaseNavigateMode LastMode = ECombatChaseNavigateMode::Orbit;
	float PreviousDist2D = -1.f;
	float OrbitAngleRad = 0.f;
	float OrbitStopTimer = 0.f;
	float OrbitMoveTimer = 0.f;
	float BlockedElapsedSec = 0.f;
	bool bOrbitStopped = false;
};
