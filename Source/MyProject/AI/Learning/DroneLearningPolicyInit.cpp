#include "DroneLearningPolicyInit.h"
#include "LearningAgentsPolicy.h"
#include "LearningAgentsCritic.h"
#include "LearningAgentsNeuralNetwork.h"
#include "LearningNeuralNetwork.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"

namespace DroneLearningPolicyInit
{
FString GetDroneTrainingSnapshotDirectory()
{
	return FPaths::ProjectSavedDir() / TEXT("DroneTraining");
}

bool TryLoadSnapshotIntoNetwork(ULearningAgentsNeuralNetwork* Net, const FString& AbsolutePath)
{
	if (!Net || !Net->NeuralNetworkData || !FPaths::FileExists(AbsolutePath))
	{
		return false;
	}
	FFilePath FP;
	FP.FilePath = AbsolutePath;
	Net->LoadNetworkFromSnapshot(FP);
	return true;
}

void ApplyDiskSnapshotsToLivePolicy(ULearningAgentsPolicy* Policy)
{
	if (!Policy)
	{
		return;
	}
	const FString Dir = GetDroneTrainingSnapshotDirectory();

	auto LoadNamed = [&Dir](ULearningAgentsNeuralNetwork* Net, const TCHAR* FileName, const TCHAR* Label)
	{
		if (!Net)
		{
			return;
		}
		const FString Path = Dir / FileName;
		if (!FPaths::FileExists(Path))
		{
			return;
		}
		if (!Net->NeuralNetworkData)
		{
			UE_LOG(LogTemp, Warning, TEXT("DroneLearningPolicyInit: skip %s snapshot (%s) — NeuralNetworkData null"), Label, *Path);
			return;
		}
		if (TryLoadSnapshotIntoNetwork(Net, Path))
		{
			UE_LOG(LogTemp, Warning, TEXT("DroneLearningPolicyInit: loaded %s snapshot: %s"), Label, *Path);
		}
	};

	LoadNamed(Policy->GetPolicyNetworkAsset(), TEXT("PolicyNet.onnx"), TEXT("Policy"));
	LoadNamed(Policy->GetEncoderNetworkAsset(), TEXT("EncoderNet.onnx"), TEXT("Encoder"));
	LoadNamed(Policy->GetDecoderNetworkAsset(), TEXT("DecoderNet.onnx"), TEXT("Decoder"));
}

void ApplyDiskSnapshotToLiveCritic(ULearningAgentsCritic* Critic)
{
	if (!Critic)
	{
		return;
	}
	ULearningAgentsNeuralNetwork* Live = Critic->GetCriticNetworkAsset();
	const FString Path = GetDroneTrainingSnapshotDirectory() / TEXT("CriticNet.onnx");
	if (TryLoadSnapshotIntoNetwork(Live, Path))
	{
		UE_LOG(LogTemp, Warning, TEXT("DroneLearningPolicyInit: loaded Critic snapshot: %s"), *Path);
	}
}

bool IsLivePolicyNetworkReady(ULearningAgentsPolicy* Policy)
{
	if (!Policy)
	{
		return false;
	}
	ULearningAgentsNeuralNetwork* P = Policy->GetPolicyNetworkAsset();
	return P && P->NeuralNetworkData && !P->NeuralNetworkData->IsEmpty();
}
}
