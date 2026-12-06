#pragma once

#include "CoreMinimal.h"
#include "AIController.h"
#include "Perception/AIPerceptionTypes.h"
#include "DroneAIController.generated.h"

class UAIPerceptionComponent;
class UAISenseConfig_Sight;

UCLASS()
class MYPROJECT_API ADroneAIController : public AAIController
{
	GENERATED_BODY()

public:
	ADroneAIController();

	virtual void Tick(float DeltaTime) override;

	/**
	 * Only actors carrying this gameplay tag will be accepted as combat targets.
	 * Tag the player character "Target.Player" in the actor tag list (Editor: Actor > Tags).
	 * Leave empty to allow any actor (original behaviour).
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI|Detection")
	FName TargetRequiredTag = "Player";

	/** Draw a debug cone each tick showing the AI perception frustum. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI|Debug")
	bool bDrawDetectionCone = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI|Debug")
	bool bDrawLastSeenDebug = false;

	/** Blackboard key names used by this controller to drive BT transitions. */
	/** Expected BT contract: Combat uses bCanSeeTarget=true, Investigate uses bCanSeeTarget=false and LostTargetElapsedSeconds < LostTargetPatrolTimeoutSeconds, Patrol uses LostTargetElapsedSeconds >= LostTargetPatrolTimeoutSeconds. */
	UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "AI|Blackboard")
	FName TargetActorKeyName = "TargetActor";

	UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "AI|Blackboard")
	FName WeaponReadyKeyName = "bWeaponReady";

	UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "AI|Blackboard")
	FName CanSeeTargetKeyName = "bCanSeeTarget";

	UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "AI|Blackboard")
	FName LastKnownLocationKeyName = "LastKnownLocation";

	UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "AI|Blackboard")
	FName PredictedInvestigateLocationKeyName = "PredictedInvestigateLocation";

	UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "AI|Blackboard")
	FName LostTargetElapsedSecondsKeyName = "LostTargetElapsedSeconds";

	UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "AI|Blackboard")
	FName TargetActorDistanceKeyName = "TargetActorDistance";

	UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "AI|Blackboard")
	FName MoveTargetLocationKeyName = "MoveTargetLocation";

	UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "AI|Blackboard")
	FName MoveTargetDistanceToTargetKeyName = "MoveTargetDistanceToTarget";

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI|Detection")
	float LostSightPredictionTime = 0.75f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI|Detection")
	float MaxPredictionDistance = 1000.f;

	/** Seconds without LOS before patrol branch wins (investigate runs while timer is below this). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI|Detection", meta = (ClampMin = "0.1", UIMin = "0.1"))
	float LostTargetPatrolTimeoutSeconds = 15.f;

	UFUNCTION(BlueprintCallable, Category = "AI|Detection")
	void ReportDamageSense(const FVector& ShotSourceLocation, AActor* OptionalSourceActor);

protected:
	virtual void BeginPlay() override;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AI|Perception")
	UAIPerceptionComponent* DronePerceptionComp;

	// Instanced so BP-derived AI controllers can inspect/tune defaults safely.
	UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Instanced, Category = "AI|Perception")
	UAISenseConfig_Sight* SightConfig;

	UFUNCTION()
	void OnTargetPerceptionUpdated(AActor* Actor, FAIStimulus Stimulus);

private:
	bool IsValidDetectionTarget(const AActor* Actor) const;
	void EnsurePerceptionConfigured();
	void WritePerceptionToBlackboard(AActor* SensedActor, bool bCanSee, const FVector& KnownLocation);
	void CacheTargetKinematics(AActor* Actor);
	FVector ComputePredictedInvestigateLocation(const FVector& FromLocation) const;
	bool HasLineOfSightToTarget(const APawn* ControlledPawn, const AActor* TargetActor) const;

	float TimeSinceLostVision = 0.f;
	/** True after sight loss while we still care about the lost target; drives timer until patrol timeout. */
	bool bLostSightTimerRunning = false;
	bool bCurrentlySeesTarget = false;
	
	UPROPERTY()
	AActor* ActiveTarget = nullptr;

	FVector LastSeenTargetLocation = FVector::ZeroVector;
	FVector LastSeenTargetVelocity = FVector::ZeroVector;
	float LastSeenTimestamp = -1.f;
};
