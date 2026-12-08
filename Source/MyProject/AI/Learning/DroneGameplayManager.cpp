#include "DroneGameplayManager.h"
#include "MyProject/AI/Drone/DronePawn.h"
#include "MyProject/AI/Drone/DroneMovementComponent.h"
#include "MyProject/AI/Learning/DroneInteractor.h"
#include "DroneLearningPolicyInit.h"
#include "LearningAgentsManager.h"
#include "LearningAgentsPolicy.h"
#include "../Drone/DroneConfig.h"
#include "LearningAgentsNeuralNetwork.h"
#include "LearningNeuralNetwork.h"
#include "DrawDebugHelpers.h"
#include "Engine/World.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"

ADroneGameplayManager::ADroneGameplayManager()
{
	PrimaryActorTick.bCanEverTick = true;

	Manager = CreateDefaultSubobject<ULearningAgentsManager>(TEXT("GameplayManager"));
	Interactor = CreateDefaultSubobject<UDroneInteractor>(TEXT("GameplayInteractor"));
	Policy = CreateDefaultSubobject<ULearningAgentsPolicy>(TEXT("GameplayPolicy"));
}

FString ADroneGameplayManager::ResolveCheckpointDirectory() const
{
	const FName ProfileId = DroneConfig ? DroneConfig->PhysicsProfile.ProfileId : FName(TEXT("ArcDrone_StandardQuad_v1"));
	const bool bUseResidual = UseHoverTrimResidualActionsForControl();
	return DroneLearningPolicyInit::GetVersionedSnapshotDirectory(ProfileId, bUseResidual);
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
		CheckpointStatusMessage = TEXT("Missing NeuralNetAsset, Policy, or Interactor.");
		UE_LOG(LogTemp, Error, TEXT("DroneGameplayManager: %s"), *CheckpointStatusMessage);
		bIsSetup = false;
		return;
	}

	const FString SnapshotDir = ResolveCheckpointDirectory();
	const FDroneCheckpointMetadata ExpectedMeta = DroneLearningPolicyInit::BuildExpectedMetadata(
		DroneConfig, nullptr, TEXT("GameplayInference"));

	FString PreloadStatus;
	const bool bSnapshotLoadedIntoAsset = DroneLearningPolicyInit::TryPreloadCompatiblePolicyAsset(
		NeuralNetAsset,
		SnapshotDir,
		ExpectedMeta,
		bAllowIncompatibleCheckpointLoad,
		PreloadStatus);

	const bool bShouldReinit = !bSnapshotLoadedIntoAsset &&
		(NeuralNetAsset == nullptr || NeuralNetAsset->NeuralNetworkData == nullptr || NeuralNetAsset->NeuralNetworkData->IsEmpty());

	ULearningAgentsManager* ManagerRef = Manager;
	ULearningAgentsInteractor* InteractorRef = Interactor;
	Policy->SetupPolicy(ManagerRef, InteractorRef, nullptr, NeuralNetAsset, nullptr, true, bShouldReinit, true);

	DroneLearningPolicyInit::ApplyDiskSnapshotsToLivePolicy(
		Policy,
		SnapshotDir,
		ExpectedMeta,
		bAllowIncompatibleCheckpointLoad);

	bIsSetup = DroneLearningPolicyInit::IsLivePolicyNetworkReady(Policy);
	CheckpointStatusMessage = FString::Printf(TEXT("%s | Ready=%s | Dir=%s"),
		*PreloadStatus, bIsSetup ? TEXT("YES") : TEXT("NO"), *SnapshotDir);

	if (!bIsSetup)
	{
		UE_LOG(LogTemp, Error, TEXT("DroneGameplayManager: Policy network not ready (%s). Inference disabled."), *CheckpointStatusMessage);
	}
	else
	{
		UE_LOG(LogTemp, Warning, TEXT("DroneGameplayManager: Ready (%s)."), *CheckpointStatusMessage);
	}
}

const TArray<float>& ADroneGameplayManager::GetPreviousActionForObs(int32 AgentId) const
{
	static TArray<float> NeutralFallback;
	if (const FDroneGameplayPilotMemory* Mem = PilotMemoryByAgentId.Find(AgentId))
	{
		return Mem->PreviousAction;
	}
	NeutralFallback = FDroneControlContract::GetNeutralPreviousActionArray(0.5f, UseHoverTrimResidualActionsForControl());
	return NeutralFallback;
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
	return FMath::Max(GetWorld() ? GetWorld()->GetDeltaSeconds() : (1.0f / 20.0f), KINDA_SMALL_NUMBER);
}

void ADroneGameplayManager::StoreAgentActionForObs(int32 AgentId, const TArray<float>& Action)
{
	if (FDroneGameplayPilotMemory* Mem = PilotMemoryByAgentId.Find(AgentId))
	{
		Mem->CurrentAction = Action;
	}
}

void ADroneGameplayManager::StoreAgentActionTelemetry(
	int32 AgentId,
	const TArray<float>& RawActions,
	const TArray<float>& LogicalCommands,
	const TArray<float>& AppliedActuators,
	int32 NonFiniteCount,
	int32 ClampedCount)
{
	if (FDroneGameplayPilotMemory* Mem = PilotMemoryByAgentId.Find(AgentId))
	{
		Mem->RawPolicyAction = RawActions;
		Mem->CurrentAction = LogicalCommands;
		Mem->AppliedActuatorAction = AppliedActuators;
		Mem->LastNonFiniteActCount = NonFiniteCount;
		Mem->LastClampedActCount = ClampedCount;
		Mem->LastInferenceTimeSec = GetWorld() ? GetWorld()->GetTimeSeconds() : 0.0;
	}
}

void ADroneGameplayManager::StoreAgentObservationTelemetry(
	int32 AgentId,
	const TArray<float>& Observation,
	int32 NonFiniteCount,
	int32 ClampedCount)
{
	if (FDroneGameplayPilotMemory* Mem = PilotMemoryByAgentId.Find(AgentId))
	{
		Mem->LatestObservation = Observation;
		Mem->LastNonFiniteObsCount = NonFiniteCount;
		Mem->LastClampedObsCount = ClampedCount;
	}
}

float ADroneGameplayManager::GetMaxAllowedSpeedForObs() const
{
	return DroneConfig ? DroneConfig->MaxAllowedSpeed : 2000.f;
}

bool ADroneGameplayManager::UseHoverTrimResidualActionsForControl() const
{
	return DroneConfig ? DroneConfig->bUseHoverTrimResidualActions : true;
}

float ADroneGameplayManager::GetResidualThrottleHalfRangeForControl() const
{
	return DroneConfig ? DroneConfig->ResidualThrottleHalfRange : 0.55f;
}

bool ADroneGameplayManager::IsDroneRegistered(const ADronePawn* Drone) const
{
	return Drone != nullptr && DroneAgentIds.Contains(const_cast<ADronePawn*>(Drone));
}

const FDroneGameplayPilotMemory* ADroneGameplayManager::FindPilotMemoryForDrone(const ADronePawn* Drone) const
{
	if (!Drone)
	{
		return nullptr;
	}
	if (const int32* AgentId = DroneAgentIds.Find(const_cast<ADronePawn*>(Drone)))
	{
		return PilotMemoryByAgentId.Find(*AgentId);
	}
	return nullptr;
}

void ADroneGameplayManager::RegisterDrone(ADronePawn* Drone)
{
	if (!Drone || ActiveDrones.Contains(Drone))
	{
		return;
	}

	if (!bIsSetup || !Manager)
	{
		UE_LOG(LogTemp, Error, TEXT("DroneGameplayManager: Cannot register '%s' — gameplay inference manager is not ready (%s)."),
			*Drone->GetName(), *CheckpointStatusMessage);
		return;
	}

	if (DroneConfig)
	{
		Drone->ApplyPhysicsProfileCalibration(DroneConfig->PhysicsProfile);
	}

	if (!Drone->MovementComp || !Drone->MovementComp->ValidateAndBuildSlotTable())
	{
		UE_LOG(LogTemp, Error, TEXT("DroneGameplayManager: Refused registration for '%s' — invalid 4-slot thruster layout (%s)."),
			*Drone->GetName(),
			Drone->MovementComp ? *Drone->MovementComp->GetThrusterOrderSignature() : TEXT("no MovementComp"));
		return;
	}

	const int32 NewAgentId = static_cast<int32>(Manager->AddAgent(Drone));
	if (NewAgentId == INDEX_NONE)
	{
		UE_LOG(LogTemp, Error, TEXT("DroneGameplayManager: Manager->AddAgent failed for '%s'."), *Drone->GetName());
		return;
	}

	const float HoverTrim = Drone->MovementComp->ComputeHoverTrimThrottle();
	FDroneGameplayPilotMemory Mem;
	Mem.ResetToNeutral(HoverTrim, UseHoverTrimResidualActionsForControl());
	if (UPrimitiveComponent* PhysBody = Drone->GetPhysicsBody())
	{
		Mem.PreviousVelocity = PhysBody->GetPhysicsLinearVelocity();
	}

	ActiveDrones.Add(Drone);
	DroneAgentIds.Add(Drone, NewAgentId);
	PilotMemoryByAgentId.Add(NewAgentId, Mem);

	Drone->RegisteredGameplayManager = this;

	UE_LOG(LogTemp, Log, TEXT("DroneGameplayManager: Registered '%s' (AgentId=%d, HoverTrim=%.3f, Slots=%s)."),
		*Drone->GetName(), NewAgentId, HoverTrim, *Drone->MovementComp->GetThrusterOrderSignature());
}

void ADroneGameplayManager::UnregisterDrone(ADronePawn* Drone)
{
	if (!Drone)
	{
		return;
	}

	if (const int32* FoundId = DroneAgentIds.Find(Drone))
	{
		if (Manager)
		{
			Manager->RemoveAgent(*FoundId);
		}
		PilotMemoryByAgentId.Remove(*FoundId);
		DroneAgentIds.Remove(Drone);
	}

	ActiveDrones.Remove(Drone);
	if (Drone->RegisteredGameplayManager == this)
	{
		Drone->RegisteredGameplayManager = nullptr;
	}
}

void ADroneGameplayManager::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	if (!bIsSetup || ActiveDrones.IsEmpty())
	{
		return;
	}

	// Prune any invalid/destroyed pawns before running inference.
	for (int32 i = ActiveDrones.Num() - 1; i >= 0; --i)
	{
		ADronePawn* Candidate = ActiveDrones[i];
		if (!IsValid(Candidate))
		{
			if (const int32* FoundId = DroneAgentIds.Find(Candidate))
			{
				if (Manager)
				{
					Manager->RemoveAgent(*FoundId);
				}
				PilotMemoryByAgentId.Remove(*FoundId);
				DroneAgentIds.Remove(Candidate);
			}
			ActiveDrones.RemoveAtSwap(i);
		}
	}

	if (ActiveDrones.IsEmpty())
	{
		return;
	}

	for (TPair<int32, FDroneGameplayPilotMemory>& Pair : PilotMemoryByAgentId)
	{
		Pair.Value.PreviousAction = Pair.Value.CurrentAction;
	}

	Policy->RunInference(0.0f);

	for (ADronePawn* Drone : ActiveDrones)
	{
		if (!IsValid(Drone))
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
		if (UPrimitiveComponent* PhysBody = Drone->GetPhysicsBody())
		{
			Mem->PreviousVelocity = PhysBody->GetPhysicsLinearVelocity();
		}
	}

	if (bDrawDebugTarget || bDrawDebugLookAt)
	{
		for (ADronePawn* Drone : ActiveDrones)
		{
			if (!IsValid(Drone))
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
