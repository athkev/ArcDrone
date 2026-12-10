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

	// Settings MUST match training (memory size is part of the network compatibility hash).
	const FLearningAgentsPolicySettings PolicySettings = DroneLearningPolicyInit::MakeDronePolicySettings();

	// Without a compatible snapshot, the asset is used only if its shape/hash matches the current schema; otherwise
	// SetupPolicy would abort. A reinitialized (random) policy is flagged loudly below.
	const bool bAssetCompatible = DroneLearningPolicyInit::IsPolicyAssetCompatible(NeuralNetAsset, Interactor, PolicySettings);
	const bool bShouldReinit = !bAssetCompatible;
	(void)bSnapshotLoadedIntoAsset;

	ULearningAgentsManager* ManagerRef = Manager;
	ULearningAgentsInteractor* InteractorRef = Interactor;
	Policy->SetupPolicy(ManagerRef, InteractorRef, nullptr, NeuralNetAsset, nullptr, true, bShouldReinit, true, PolicySettings);

	if (!bShouldReinit)
	{
		DroneLearningPolicyInit::ApplyDiskSnapshotsToLivePolicy(
			Policy,
			SnapshotDir,
			ExpectedMeta,
			bAllowIncompatibleCheckpointLoad);
	}

	bIsSetup = DroneLearningPolicyInit::IsLivePolicyNetworkReady(Policy);
	CheckpointStatusMessage = FString::Printf(TEXT("%s | Ready=%s | Dir=%s%s"),
		*PreloadStatus, bIsSetup ? TEXT("YES") : TEXT("NO"), *SnapshotDir,
		bShouldReinit ? TEXT(" | WARNING: UNTRAINED (asset incompatible with schema v4 — retrain)") : TEXT(""));
	if (bShouldReinit)
	{
		UE_LOG(LogTemp, Error, TEXT("DroneGameplayManager: NeuralNetAsset is empty or incompatible with observation schema v%d / network settings. Running an UNTRAINED policy."),
			DroneSchemaConstants::ObservationSchemaVersion);
	}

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
	// Matches ADroneTrainingManager::GetObservationDeltaTimeForObs (returns its fixed RLStepInterval).
	return FMath::Max(InferenceStepInterval, KINDA_SMALL_NUMBER);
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

void ADroneGameplayManager::GetTargetVelocitiesForObs(int32 AgentId, FVector& OutTargetVelocity, FVector& OutLookAtVelocity) const
{
	OutTargetVelocity = FVector::ZeroVector;
	OutLookAtVelocity = FVector::ZeroVector;
	if (const FDroneGameplayPilotMemory* Mem = PilotMemoryByAgentId.Find(AgentId))
	{
		OutTargetVelocity = Mem->TargetVelocity;
		OutLookAtVelocity = Mem->LookAtVelocity;
	}
}

void ADroneGameplayManager::UpdateTargetVelocityEstimates(float ElapsedStepSec)
{
	const float Dt = FMath::Max(ElapsedStepSec, KINDA_SMALL_NUMBER);
	const float JumpThreshold = DroneConfig ? DroneConfig->TargetJumpSpeedThresholdCmSec : 2500.f;

	for (ADronePawn* Drone : ActiveDrones)
	{
		if (!IsValid(Drone))
		{
			continue;
		}
		const int32* IdPtr = DroneAgentIds.Find(Drone);
		FDroneGameplayPilotMemory* Mem = IdPtr ? PilotMemoryByAgentId.Find(*IdPtr) : nullptr;
		if (!Mem)
		{
			continue;
		}

		// Target: BT commander target. No target => zero velocity (matches the observation's "target = self" fallback).
		if (Drone->HasCommanderTarget())
		{
			const FVector Cur = Drone->GetCommanderTargetLocation();
			FVector Vel = Mem->bHasPrevTarget ? (Cur - Mem->PrevTargetWorld) / Dt : FVector::ZeroVector;
			if (Vel.SizeSquared() > FMath::Square(JumpThreshold))
			{
				Vel = FVector::ZeroVector; // BT re-assignment / teleport, not motion
			}
			Mem->TargetVelocity = Vel;
			Mem->PrevTargetWorld = Cur;
			Mem->bHasPrevTarget = true;
		}
		else
		{
			Mem->TargetVelocity = FVector::ZeroVector;
			Mem->bHasPrevTarget = false;
		}

		FVector LookAtWorld;
		if (Drone->GetCommanderLookAtTarget(LookAtWorld))
		{
			FVector Vel = Mem->bHasPrevLookAt ? (LookAtWorld - Mem->PrevLookAtWorld) / Dt : FVector::ZeroVector;
			if (Vel.SizeSquared() > FMath::Square(JumpThreshold))
			{
				Vel = FVector::ZeroVector;
			}
			Mem->LookAtVelocity = Vel;
			Mem->PrevLookAtWorld = LookAtWorld;
			Mem->bHasPrevLookAt = true;
		}
		else
		{
			Mem->LookAtVelocity = FVector::ZeroVector;
			Mem->bHasPrevLookAt = false;
		}
	}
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
		Drone->ApplyThrusterDamageModel(DroneConfig->bScaleMaxThrustWithHealth, DroneConfig->MinDegradedThrustFraction);
		if (Drone->MovementComp)
		{
			Drone->MovementComp->SetMomentBalancedHoverTrimEnabled(DroneConfig->bUseMomentBalancedHoverTrim);
		}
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

	// Fixed-rate decisions, identical cadence to training (timer reset to 0 like ADroneTrainingManager::Tick).
	// Actuator targets persist on the movement component between decisions.
	InferenceStepTimer += DeltaTime;
	const bool bRunDecisionStep = InferenceStepTimer >= InferenceStepInterval;
	if (bRunDecisionStep)
	{
		const float ElapsedStepSec = InferenceStepTimer;
		InferenceStepTimer = 0.f;

		for (TPair<int32, FDroneGameplayPilotMemory>& Pair : PilotMemoryByAgentId)
		{
			Pair.Value.PreviousAction = Pair.Value.CurrentAction;
		}

		UpdateTargetVelocityEstimates(ElapsedStepSec);

		Policy->RunInference(0.0f);

		// Snapshot velocity right after the observation was gathered, so the next step's
		// acceleration observation spans exactly one decision interval (same as training).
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
