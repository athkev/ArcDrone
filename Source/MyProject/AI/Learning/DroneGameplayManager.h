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

	UPROPERTY(EditAnywhere, Category = "Debug")
	bool bDrawDebugTarget = true;

	UPROPERTY(EditAnywhere, Category = "Debug")
	bool bDrawDebugLookAt = true;

private:
	FString ResolveCheckpointDirectory() const;

	UPROPERTY()
	TArray<ADronePawn*> ActiveDrones;

	UPROPERTY()
	TMap<ADronePawn*, int32> DroneAgentIds;

	TMap<int32, FDroneGameplayPilotMemory> PilotMemoryByAgentId;

	bool bIsSetup = false;
	FString CheckpointStatusMessage = TEXT("Not initialized");
};
