#pragma once

#include "CoreMinimal.h"
#include "../Drone/DroneControlContract.h"

class ULearningAgentsPolicy;
class ULearningAgentsCritic;
class ULearningAgentsNeuralNetwork;
class ULearningAgentsInteractor;
struct FLearningAgentsPolicySettings;
struct FLearningAgentsCriticSettings;
class UDroneConfig;
class ADronePawn;

struct MYPROJECT_API FDroneCheckpointMetadata
{
	int32 ObservationSchemaVersion = DroneSchemaConstants::ObservationSchemaVersion;
	int32 ActionSchemaVersion = DroneSchemaConstants::ActionSchemaVersion;
	int32 ObservationDim = DroneSchemaConstants::ObservationDim;
	int32 ActionDim = DroneSchemaConstants::ActionDim;
	FString ActionContract;
	FString ThrusterSlotOrder = TEXT("FL|FR|BL|BR");
	FString PhysicsProfileId = TEXT("ArcDrone_StandardQuad_v1");
	float HullMassKg = 4.0f;
	FString EngineVersion;
	FString TrainingPhase;
	FString SavedTimestampIso;
	TArray<FString> ObservationLabels;
};

/** Shared Learning Agents policy/critic ONNX snapshot I/O with schema & physics calibration verification. */
namespace DroneLearningPolicyInit
{
	MYPROJECT_API FString GetLegacyDroneTrainingSnapshotDirectory();

	/** Returns the versioned checkpoint directory so v2 runs never overwrite or silently load legacy snapshots. */
	MYPROJECT_API FString GetVersionedSnapshotDirectory(const FName& PhysicsProfileId, bool bUseHoverTrimResidual);

	MYPROJECT_API FString GetDroneTrainingSnapshotDirectory();

	MYPROJECT_API FDroneCheckpointMetadata BuildExpectedMetadata(
		const UDroneConfig* Config,
		const ADronePawn* SampleDrone,
		const FString& PhaseName);

	MYPROJECT_API bool WriteCheckpointMetadata(const FString& SnapshotDir, const FDroneCheckpointMetadata& Meta);
	MYPROJECT_API bool ReadCheckpointMetadata(const FString& SnapshotDir, FDroneCheckpointMetadata& OutMeta);
	MYPROJECT_API bool ValidateMetadataCompatibility(
		const FDroneCheckpointMetadata& Found,
		const FDroneCheckpointMetadata& Expected,
		FString& OutMismatchReason);

	/**
	 * Compatibility-aware pre-SetupPolicy loader for PolicyNet.onnx into NeuralNetAsset.
	 * Refuses to load if schema_metadata.json is missing or incompatible (unless bAllowIncompatibleLoad is explicitly true).
	 */
	MYPROJECT_API bool TryPreloadCompatiblePolicyAsset(
		ULearningAgentsNeuralNetwork* PolicyAsset,
		const FString& SnapshotDir,
		const FDroneCheckpointMetadata& ExpectedMeta,
		bool bAllowIncompatibleLoad,
		FString& OutStatus);

	/** Compatibility-aware pre-SetupCritic loader for CriticNet.onnx into CriticAsset. */
	MYPROJECT_API bool TryPreloadCompatibleCriticAsset(
		ULearningAgentsNeuralNetwork* CriticAsset,
		const FString& SnapshotDir,
		const FDroneCheckpointMetadata& ExpectedMeta,
		bool bAllowIncompatibleLoad,
		FString& OutStatus);

	/** Load ONNX from disk into live policy sub-networks (policy MLP, encoder, decoder). */
	MYPROJECT_API void ApplyDiskSnapshotsToLivePolicy(
		ULearningAgentsPolicy* Policy,
		const FString& SnapshotDir,
		const FDroneCheckpointMetadata& ExpectedMeta,
		bool bAllowIncompatibleLoad);

	/** Overload using default versioned directory (safe compatibility check enabled). */
	MYPROJECT_API void ApplyDiskSnapshotsToLivePolicy(ULearningAgentsPolicy* Policy);

	/** Load critic snapshot if compatible. */
	MYPROJECT_API void ApplyDiskSnapshotToLiveCritic(
		ULearningAgentsCritic* Critic,
		const FString& SnapshotDir,
		const FDroneCheckpointMetadata& ExpectedMeta,
		bool bAllowIncompatibleLoad);

	MYPROJECT_API void ApplyDiskSnapshotToLiveCritic(ULearningAgentsCritic* Critic);

	MYPROJECT_API bool IsLivePolicyNetworkReady(ULearningAgentsPolicy* Policy);
	MYPROJECT_API bool TryLoadSnapshotIntoNetwork(ULearningAgentsNeuralNetwork* Net, const FString& AbsolutePath);

	/** Single source of truth for policy network settings (training AND gameplay must match, esp. memory size). */
	MYPROJECT_API FLearningAgentsPolicySettings MakeDronePolicySettings();

	/** Single source of truth for critic network settings. */
	MYPROJECT_API FLearningAgentsCriticSettings MakeDroneCriticSettings();

	/**
	 * True if PolicyAsset holds a non-empty network whose Learning Agents compatibility hash matches what
	 * ULearningAgentsPolicy::SetupPolicy expects for this interactor + settings. If this is false and the asset
	 * is passed with bReinitializePolicyNetwork = false, SetupPolicy logs an error and aborts.
	 * Interactor must already be set up.
	 */
	MYPROJECT_API bool IsPolicyAssetCompatible(
		const ULearningAgentsNeuralNetwork* PolicyAsset,
		const ULearningAgentsInteractor* Interactor,
		const FLearningAgentsPolicySettings& PolicySettings);

	/** Same check for the critic (hash = memory state size + encoded observation size). */
	MYPROJECT_API bool IsCriticAssetCompatible(
		const ULearningAgentsNeuralNetwork* CriticAsset,
		const ULearningAgentsInteractor* Interactor,
		const FLearningAgentsPolicySettings& PolicySettings);
}
