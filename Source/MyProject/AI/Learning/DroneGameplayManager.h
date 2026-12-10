#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "DronePolicyEpisodeState.h"
#include "MyProject/AI/Drone/DroneControlContract.h"
#include "DroneGameplayManager.generated.h"

class ULearningAgentsManager;
class UDroneInteractor;
class ULearningAgentsPolicy;
class UDroneConfig;
class ADronePawn;

/** Per-agent buffers for observation parity with training (prev action / velocity / telemetry). */
struct FDroneGameplayPilotMemory
{
	TArray<float> PreviousAction;
	TArray<float> CurrentAction;
	TArray<float> RawPolicyAction;
	TArray<float> AppliedActuatorAction;
	TArray<float> LatestObservation;
	FVector PreviousVelocity = FVector::ZeroVector;

	/** Finite-difference velocity estimates of the BT-driven target / look-at (same method as training). */
	FVector TargetVelocity = FVector::ZeroVector;
	FVector LookAtVelocity = FVector::ZeroVector;
	FVector PrevTargetWorld = FVector::ZeroVector;
	FVector PrevLookAtWorld = FVector::ZeroVector;
	bool bHasPrevTarget = false;
	bool bHasPrevLookAt = false;

	int32 LastNonFiniteObsCount = 0;
	int32 LastClampedObsCount = 0;
	int32 LastNonFiniteActCount = 0;
	int32 LastClampedActCount = 0;
	double LastInferenceTimeSec = -1.0;

	FDroneGameplayPilotMemory()
	{
		ResetToNeutral(0.5f, true);
	}

	void ResetToNeutral(float HoverTrimThrottle, bool bUseHoverTrimResidual)
	{
		PreviousAction = FDroneControlContract::GetNeutralPreviousActionArray(HoverTrimThrottle, bUseHoverTrimResidual);
		CurrentAction = PreviousAction;
		RawPolicyAction = FDroneControlContract::GetNeutralPreviousActionArray(HoverTrimThrottle, bUseHoverTrimResidual);
		AppliedActuatorAction = FDroneControlContract::GetNeutralAppliedActionArray(HoverTrimThrottle);
		LatestObservation.Init(0.f, DroneSchemaConstants::ObservationDim);
		PreviousVelocity = FVector::ZeroVector;
		TargetVelocity = FVector::ZeroVector;
		LookAtVelocity = FVector::ZeroVector;
		bHasPrevTarget = false;
		bHasPrevLookAt = false;
	}
};

UCLASS()
class MYPROJECT_API ADroneGameplayManager : public AActor, public IDronePolicyEpisodeState
{
	GENERATED_BODY()

public:
	ADroneGameplayManager();
	virtual void Tick(float DeltaTime) override;

	UFUNCTION(BlueprintCallable, Category = "Learning")
	void RegisterDrone(ADronePawn* Drone);

	UFUNCTION(BlueprintCallable, Category = "Learning")
	void UnregisterDrone(ADronePawn* Drone);

	// IDronePolicyEpisodeState
	virtual const TArray<float>& GetPreviousActionForObs(int32 AgentId) const override;
	virtual FVector GetPreviousVelocityForObs(int32 AgentId) const override;
	virtual float GetObservationDeltaTimeForObs() const override;
	virtual void StoreAgentActionForObs(int32 AgentId, const TArray<float>& Action) override;
	virtual void StoreAgentActionTelemetry(
		int32 AgentId,
		const TArray<float>& RawActions,
		const TArray<float>& LogicalCommands,
		const TArray<float>& AppliedActuators,
		int32 NonFiniteCount,
		int32 ClampedCount) override;
	virtual void StoreAgentObservationTelemetry(
		int32 AgentId,
		const TArray<float>& Observation,
		int32 NonFiniteCount,
		int32 ClampedCount) override;
	virtual float GetMaxAllowedSpeedForObs() const override;
	virtual bool UseHoverTrimResidualActionsForControl() const override;
	virtual float GetResidualThrottleHalfRangeForControl() const override;
	virtual void GetTargetVelocitiesForObs(int32 AgentId, FVector& OutTargetVelocity, FVector& OutLookAtVelocity) const override;

	/** Diagnostic accessors for BT/telemetry inspection. */
	UFUNCTION(BlueprintPure, Category = "Learning|Diagnostics")
	bool IsPolicyReady() const { return bIsSetup; }

	UFUNCTION(BlueprintPure, Category = "Learning|Diagnostics")
	bool IsDroneRegistered(const ADronePawn* Drone) const;

	UFUNCTION(BlueprintPure, Category = "Learning|Diagnostics")
	FString GetCheckpointStatusMessage() const { return CheckpointStatusMessage; }

	const FDroneGameplayPilotMemory* FindPilotMemoryForDrone(const ADronePawn* Drone) const;
	const UDroneConfig* GetDroneConfig() const { return DroneConfig; }

protected:
	virtual void BeginPlay() override;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Learning")
	class UDroneConfig* DroneConfig = nullptr;

	/** Assign the trained neural network Asset here! */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Learning")
	TObjectPtr<class ULearningAgentsNeuralNetwork> NeuralNetAsset;

	/** Refuse incompatible snapshots by default; enable only for explicit manual override. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Learning|Checkpoints")
	bool bAllowIncompatibleCheckpointLoad = false;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Learning")
	ULearningAgentsManager* Manager = nullptr;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Learning")
	UDroneInteractor* Interactor = nullptr;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Learning")
	ULearningAgentsPolicy* Policy = nullptr;

	/** Fixed policy decision interval (s). MUST match ADroneTrainingManager::RLStepInterval (default 0.05 = 20 Hz)
	 *  so observations (previous action, acceleration) and actuator lag match the conditions the policy was trained under. */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Learning", meta = (ClampMin = "0.005"))
	float InferenceStepInterval = 0.05f;

	UPROPERTY(EditAnywhere, Category = "Debug")
	bool bDrawDebugTarget = true;

	UPROPERTY(EditAnywhere, Category = "Debug")
	bool bDrawDebugLookAt = true;

private:
	FString ResolveCheckpointDirectory() const;

	/** Updates per-drone target / look-at velocity estimates from commander (BT) state over one decision step. */
	void UpdateTargetVelocityEstimates(float ElapsedStepSec);

	UPROPERTY()
	TArray<ADronePawn*> ActiveDrones;

	UPROPERTY()
	TMap<ADronePawn*, int32> DroneAgentIds;

	TMap<int32, FDroneGameplayPilotMemory> PilotMemoryByAgentId;

	bool bIsSetup = false;
	float InferenceStepTimer = 0.f;
	FString CheckpointStatusMessage = TEXT("Not initialized");
};
