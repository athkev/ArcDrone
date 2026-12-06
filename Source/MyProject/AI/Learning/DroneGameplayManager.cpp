#include "DroneGameplayManager.h"
#include "MyProject/AI/Drone/DronePawn.h"
#include "MyProject/AI/Learning/DroneInteractor.h"
#include "DroneLearningPolicyInit.h"
#include "LearningAgentsManager.h"
#include "LearningAgentsPolicy.h"
#include "../Drone/DroneConfig.h"
#include "LearningAgentsNeuralNetwork.h"
#include "LearningNeuralNetwork.h"
#include "DrawDebugHelpers.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"

ADroneGameplayManager::ADroneGameplayManager()
{
	PrimaryActorTick.bCanEverTick = true;

	Manager = CreateDefaultSubobject<ULearningAgentsManager>(TEXT("GameplayManager"));
	Interactor = CreateDefaultSubobject<UDroneInteractor>(TEXT("GameplayInteractor"));
	Policy = CreateDefaultSubobject<ULearningAgentsPolicy>(TEXT("GameplayPolicy"));
}

void ADroneGameplayManager::BeginPlay()
{
	Super::BeginPlay();

	if (Interactor)
	{
		Interactor->SetupInteractor(Manager);
	}
	if (Manager)
	{
		Manager->SetMaxAgentNum(256);
	}

	if (!NeuralNetAsset || !Policy || !Interactor)
	{
		UE_LOG(LogTemp, Error, TEXT("DroneGameplayManager: missing NeuralNetAsset, Policy, or Interactor."));
		bIsSetup = false;
		return;
	}

	ULearningAgentsManager* ManagerRef = Manager;
	ULearningAgentsInteractor* InteractorRef = Interactor;

	const FString PolicySnapshotPath = DroneLearningPolicyInit::GetDroneTrainingSnapshotDirectory() / TEXT("PolicyNet.onnx");
	bool bSnapshotLoadedIntoAsset = false;
	if (NeuralNetAsset->NeuralNetworkData && FPaths::FileExists(PolicySnapshotPath))
	{
		FFilePath FP;
		FP.FilePath = PolicySnapshotPath;
		NeuralNetAsset->LoadNetworkFromSnapshot(FP);
		bSnapshotLoadedIntoAsset = true;
		UE_LOG(LogTemp, Warning, TEXT("DroneGameplayManager: Policy snapshot loaded into asset: %s"), *PolicySnapshotPath);
	}
	else if (NeuralNetAsset && !NeuralNetAsset->NeuralNetworkData && FPaths::FileExists(PolicySnapshotPath))
	{
		UE_LOG(LogTemp, Warning, TEXT("DroneGameplayManager: NeuralNetAsset has null NeuralNetworkData — "
			"skipping pre-SetupPolicy snapshot; live nets will load from disk after SetupPolicy."));
	}

	const bool bShouldReinit = !bSnapshotLoadedIntoAsset &&
		(NeuralNetAsset == nullptr || NeuralNetAsset->NeuralNetworkData == nullptr || NeuralNetAsset->NeuralNetworkData->IsEmpty());

	Policy->SetupPolicy(ManagerRef, InteractorRef, nullptr, NeuralNetAsset, nullptr, true, bShouldReinit, true);

	DroneLearningPolicyInit::ApplyDiskSnapshotsToLivePolicy(Policy);

	bIsSetup = DroneLearningPolicyInit::IsLivePolicyNetworkReady(Policy);
	if (!bIsSetup)
	{
		UE_LOG(LogTemp, Error, TEXT("DroneGameplayManager: Policy network not ready after SetupPolicy + snapshot pass. Inference disabled."));
	}
}

const TArray<float>& ADroneGameplayManager::GetPreviousActionForObs(int32 AgentId) const
{
	static TArray<float> EmptyFallback;
	if (const FDroneGameplayPilotMemory* Mem = PilotMemoryByAgentId.Find(AgentId))
	{
		return Mem->PreviousAction;
	}
	EmptyFallback.Init(0.5f, 8);
	return EmptyFallback;
}

FVector ADroneGameplayManager::GetPreviousVelocityForObs(int32 AgentId) const
{
	if (const FDroneGameplayPilotMemory* Mem = PilotMemoryByAgentId.Find(AgentId))
	{
		return Mem->PreviousVelocity;
	}
	return FVector::ZeroVector;
}

float ADroneGameplayManager::GetObservationDeltaTimeForObs() const
{
	// Gameplay inference runs per-frame, unlike training's fixed RL step.
	return FMath::Max(GetWorld() ? GetWorld()->GetDeltaSeconds() : (1.0f / 20.0f), KINDA_SMALL_NUMBER);
}

void ADroneGameplayManager::StoreAgentActionForObs(int32 AgentId, const TArray<float>& Action)
{
	    if (FDroneGameplayPilotMemory* Mem = PilotMemoryByAgentId.Find(AgentId))
    {
        Mem->CurrentAction = Action;
    }
}

float ADroneGameplayManager::GetMaxAllowedSpeedForObs() const
{
    return DroneConfig ? DroneConfig->MaxAllowedSpeed : 2000.f;
}

void ADroneGameplayManager::RegisterDrone(ADronePawn* Drone)
{
	if (!Drone || ActiveDrones.Contains(Drone) || !bIsSetup)
	{
		return;
	}

	const int32 NewAgentId = static_cast<int32>(Manager->AddAgent(Drone));

	ActiveDrones.Add(Drone);
	DroneAgentIds.Add(Drone, NewAgentId);
	PilotMemoryByAgentId.Add(NewAgentId, FDroneGameplayPilotMemory());

	Drone->RegisteredGameplayManager = this;
}

void ADroneGameplayManager::UnregisterDrone(ADronePawn* Drone)
{
	if (!Drone || !ActiveDrones.Contains(Drone) || !bIsSetup)
	{
		return;
	}

	if (const int32* FoundId = DroneAgentIds.Find(Drone))
	{
		Manager->RemoveAgent(*FoundId);
		PilotMemoryByAgentId.Remove(*FoundId);
		DroneAgentIds.Remove(Drone);
	}

	ActiveDrones.Remove(Drone);
	Drone->RegisteredGameplayManager = nullptr;
}

void ADroneGameplayManager::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	if (bIsSetup && ActiveDrones.Num() > 0)
	{
		for (TPair<int32, FDroneGameplayPilotMemory>& Pair : PilotMemoryByAgentId)
		{
			Pair.Value.PreviousAction = Pair.Value.CurrentAction;
		}

		Policy->RunInference(0.0f);

		for (ADronePawn* Drone : ActiveDrones)
		{
			if (!Drone)
			{
				continue;
			}
			const int32* IdPtr = DroneAgentIds.Find(Drone);
			if (!IdPtr)
			{
				continue;
			}
			FDroneGameplayPilotMemory* Mem = PilotMemoryByAgentId.Find(*IdPtr);
			if (!Mem)
			{
				continue;
			}
			if (UPrimitiveComponent* RootComp = Cast<UPrimitiveComponent>(Drone->GetRootComponent()))
			{
				Mem->PreviousVelocity = RootComp->GetPhysicsLinearVelocity();
			}
		}

		if (bDrawDebugTarget || bDrawDebugLookAt)
		{
			for (ADronePawn* Drone : ActiveDrones)
			{
				if (!Drone)
				{
					continue;
				}
				if (bDrawDebugTarget && Drone->HasCommanderTarget())
				{
					DrawDebugSphere(GetWorld(), Drone->GetCommanderTargetLocation(), 60.f, 12, FColor::Green, false, -1.f);
				}

				FVector LookAtTarget;
				if (bDrawDebugLookAt && Drone->GetCommanderLookAtTarget(LookAtTarget))
				{
					DrawDebugSphere(GetWorld(), LookAtTarget, 40.f, 12, FColor::Cyan, false, -1.f, 0, 1.0f);
					DrawDebugLine(GetWorld(), Drone->GetActorLocation(), LookAtTarget, FColor::Cyan, false, -1.f, 0, 1.0f);
				}
			}
		}
	}
}
