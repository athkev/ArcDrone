#pragma once

#include "CoreMinimal.h"

class ULearningAgentsPolicy;
class ULearningAgentsCritic;
class ULearningAgentsNeuralNetwork;

/** Shared Learning Agents policy/critic ONNX snapshot I/O for training and gameplay maps. */
namespace DroneLearningPolicyInit
{
MYPROJECT_API FString GetDroneTrainingSnapshotDirectory();

/** Load ONNX from disk into live policy sub-networks (policy MLP, encoder, decoder). Safe no-op if files or data are missing. */
MYPROJECT_API void ApplyDiskSnapshotsToLivePolicy(ULearningAgentsPolicy* Policy);

/** Load critic snapshot if present. */
MYPROJECT_API void ApplyDiskSnapshotToLiveCritic(ULearningAgentsCritic* Critic);

/** True when the policy has initialized neural data suitable for inference/training. */
MYPROJECT_API bool IsLivePolicyNetworkReady(ULearningAgentsPolicy* Policy);

MYPROJECT_API bool TryLoadSnapshotIntoNetwork(ULearningAgentsNeuralNetwork* Net, const FString& AbsolutePath);
}
