#pragma once

#include "CoreMinimal.h"
#include "AIController.h"
#include "Perception/AIPerceptionTypes.h"
#include "DroneAIController.generated.h"

class UAIPerceptionComponent;
class UAISenseConfig_Sight;
class UBlackboardComponent;

USTRUCT(BlueprintType)
struct MYPROJECT_API FDronePilotDiagnosticReport
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly, Category = "AI|Diagnostics")
	bool bControllerPossessesPawn = false;

	UPROPERTY(BlueprintReadOnly, Category = "AI|Diagnostics")
	bool bBrainRunning = false;

	UPROPERTY(BlueprintReadOnly, Category = "AI|Diagnostics")
	bool bBlackboardValid = false;

	UPROPERTY(BlueprintReadOnly, Category = "AI|Diagnostics")
	bool bBlackboardKeysValid = false;

	UPROPERTY(BlueprintReadOnly, Category = "AI|Diagnostics")
	bool bGameplayManagerPresent = false;

	UPROPERTY(BlueprintReadOnly, Category = "AI|Diagnostics")
	bool bPolicyReady = false;

	UPROPERTY(BlueprintReadOnly, Category = "AI|Diagnostics")
	bool bDroneRegisteredForInference = false;

	UPROPERTY(BlueprintReadOnly, Category = "AI|Diagnostics")
	bool bThrusterLayoutValid = false;

	UPROPERTY(BlueprintReadOnly, Category = "AI|Diagnostics")
	bool bMovementApplyingForces = false;

	UPROPERTY(BlueprintReadOnly, Category = "AI|Diagnostics")
	double LastInferenceAgeSec = -1.0;

	UPROPERTY(BlueprintReadOnly, Category = "AI|Diagnostics")
	FString Summary;
};

UCLASS()
class MYPROJECT_API ADroneAIController : public AAIController
{
	GENERATED_BODY()

public:
	ADroneAIController();

	virtual void Tick(float DeltaTime) override;
	virtual void OnPossess(APawn* InPawn) override;
	virtual void OnUnPossess() override;
	virtual bool InitializeBlackboard(UBlackboardComponent& BlackboardComp, UBlackboardData& BlackboardAsset) override;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI|Detection")
	FName TargetRequiredTag = "Player";

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI|Debug")
	bool bDrawDetectionCone = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI|Debug")
	bool bDrawLastSeenDebug = false;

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

	/** Optional Blackboard key (String or Name) recording route state from FDroneNavFollowUtils. */
	UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Category = "AI|Blackboard")
	FName NavRouteStatusKeyName = "NavRouteStatus";

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI|Detection")
	float LostSightPredictionTime = 0.75f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI|Detection")
	float MaxPredictionDistance = 1000.f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "AI|Detection", meta = (ClampMin = "0.1", UIMin = "0.1"))
	float LostTargetPatrolTimeoutSeconds = 15.f;

	UFUNCTION(BlueprintCallable, Category = "AI|Detection")
	void ReportDamageSense(const FVector& ShotSourceLocation, AActor* OptionalSourceActor);

	/** Called by the pawn when it dies: stops the behavior tree, movement, focus, perception and ticking. */
	UFUNCTION(BlueprintCallable, Category = "AI|Lifecycle")
	void HandleControlledPawnDeath();

	/** Evaluates two-layer BT + GameplayManager inference health. */
	UFUNCTION(BlueprintCallable, Category = "AI|Diagnostics")
	FDronePilotDiagnosticReport BuildPilotDiagnosticReport() const;

	bool AreBlackboardKeysValid() const { return bBlackboardContractValid; }
	bool HasActiveTarget() const { return IsValid(ActiveTarget); }
	bool IsCurrentlySeeingTarget() const { return bCurrentlySeesTarget; }
	float GetTimeSinceLostVision() const { return TimeSinceLostVision; }
	FVector GetLastSeenTargetLocation() const { return LastSeenTargetLocation; }
	FVector GetPredictedInvestigateLocation() const { return ComputePredictedInvestigateLocation(LastSeenTargetLocation); }

protected:
	virtual void BeginPlay() override;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "AI|Perception")
	UAIPerceptionComponent* DronePerceptionComp;

	UPROPERTY(EditDefaultsOnly, BlueprintReadWrite, Instanced, Category = "AI|Perception")
	UAISenseConfig_Sight* SightConfig;

	UFUNCTION()
	void OnTargetPerceptionUpdated(AActor* Actor, FAIStimulus Stimulus);

private:
	bool IsValidDetectionTarget(const AActor* Actor) const;
	void EnsurePerceptionConfigured();
	void BindPerceptionDelegateIdempotent();
	void ResetPerceptionAndBlackboardState();
	bool ValidateBlackboardContract(const UBlackboardData* BBAsset) const;
	void WritePerceptionToBlackboard(AActor* SensedActor, bool bCanSee, const FVector& KnownLocation);
	void CacheTargetKinematics(AActor* Actor);
	FVector ComputePredictedInvestigateLocation(const FVector& FromLocation) const;
	bool HasLineOfSightToTarget(const APawn* ControlledPawn, const AActor* TargetActor) const;
	void ClearInvalidTarget();

	float TimeSinceLostVision = 0.f;
	bool bLostSightTimerRunning = false;
	bool bCurrentlySeesTarget = false;
	bool bBlackboardContractValid = false;
	bool bLoggedMissingGameplayManager = false;

	UPROPERTY()
	AActor* ActiveTarget = nullptr;

	FVector LastSeenTargetLocation = FVector::ZeroVector;
	FVector LastSeenTargetVelocity = FVector::ZeroVector;
	float LastSeenTimestamp = -1.f;
};
