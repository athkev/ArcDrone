#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "DronePolicyEpisodeState.h"
#include "DroneGameplayManager.generated.h"

class ULearningAgentsManager;
class UDroneInteractor;
class ULearningAgentsPolicy;
class ADronePawn;

/** Per-agent buffers for observation parity with training (prev action / velocity). */
struct FDroneGameplayPilotMemory
{
	TArray<float> PreviousAction;
	TArray<float> CurrentAction;
	FVector PreviousVelocity = FVector::ZeroVector;

	FDroneGameplayPilotMemory()
	{
		PreviousAction.Init(0.5f, 8);
		CurrentAction.Init(0.5f, 8);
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
	virtual float GetMaxAllowedSpeedForObs() const override;

protected:
	virtual void BeginPlay() override;

	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Learning")
	class UDroneConfig* DroneConfig;

	/** Assign the trained neural network Asset here! */
	UPROPERTY(EditAnywhere, BlueprintReadOnly, Category = "Learning")
	TObjectPtr<class ULearningAgentsNeuralNetwork> NeuralNetAsset;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Learning")
	ULearningAgentsManager* Manager;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Learning")
	UDroneInteractor* Interactor;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Learning")
	ULearningAgentsPolicy* Policy;

	UPROPERTY(EditAnywhere, Category = "Debug")
	bool bDrawDebugTarget = true;

	UPROPERTY(EditAnywhere, Category = "Debug")
	bool bDrawDebugLookAt = true;

private:
	UPROPERTY()
	TArray<ADronePawn*> ActiveDrones;

	UPROPERTY()
	TMap<ADronePawn*, int32> DroneAgentIds;

	TMap<int32, FDroneGameplayPilotMemory> PilotMemoryByAgentId;

	bool bIsSetup = false;
};
