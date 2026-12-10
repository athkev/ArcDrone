#include "DroneLearningPolicyInit.h"
#include "LearningAgentsPolicy.h"
#include "LearningAgentsCritic.h"
#include "LearningAgentsNeuralNetwork.h"
#include "LearningNeuralNetwork.h"
#include "LearningAgentsInteractor.h"
#include "Hash/CityHash.h"
#include "MyProject/AI/Drone/DroneConfig.h"
#include "MyProject/AI/Drone/DronePawn.h"
#include "MyProject/AI/Drone/DroneControlContract.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include "Misc/EngineVersion.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"

namespace DroneLearningPolicyInit
{
	static constexpr TCHAR MetadataFileName[] = TEXT("schema_metadata.json");

	FString GetLegacyDroneTrainingSnapshotDirectory()
	{
		return FPaths::ProjectSavedDir() / TEXT("DroneTraining");
	}

	FString GetVersionedSnapshotDirectory(const FName& PhysicsProfileId, bool bUseHoverTrimResidual)
	{
		FString SafeProfile = PhysicsProfileId.IsNone() ? TEXT("DefaultProfile") : PhysicsProfileId.ToString();
		SafeProfile.ReplaceInline(TEXT(" "), TEXT("_"));
		SafeProfile.ReplaceInline(TEXT("/"), TEXT("_"));
		SafeProfile.ReplaceInline(TEXT("\\"), TEXT("_"));

		const FString ContractTag = bUseHoverTrimResidual ? TEXT("HoverTrim") : TEXT("Direct");
		const FString FolderName = FString::Printf(
			TEXT("v%d_Obs%d_Act%d_%s_%s"),
			DroneSchemaConstants::ObservationSchemaVersion,
			DroneSchemaConstants::ObservationDim,
			DroneSchemaConstants::ActionDim,
			*ContractTag,
			*SafeProfile);
		return GetLegacyDroneTrainingSnapshotDirectory() / FolderName;
	}

	FString GetDroneTrainingSnapshotDirectory()
	{
		return GetVersionedSnapshotDirectory(TEXT("ArcDrone_StandardQuad_v1"), true);
	}

	FDroneCheckpointMetadata BuildExpectedMetadata(
		const UDroneConfig* Config,
		const ADronePawn* SampleDrone,
		const FString& PhaseName)
	{
		FDroneCheckpointMetadata Meta;
		Meta.ObservationSchemaVersion = DroneSchemaConstants::ObservationSchemaVersion;
		Meta.ActionSchemaVersion = DroneSchemaConstants::ActionSchemaVersion;
		Meta.ObservationDim = DroneSchemaConstants::ObservationDim;
		Meta.ActionDim = DroneSchemaConstants::ActionDim;

		const bool bUseResidual = Config ? Config->bUseHoverTrimResidualActions : true;
		Meta.ActionContract = DroneSchemaConstants::GetActionContractName(bUseResidual);
		Meta.ThrusterSlotOrder = TEXT("FL|FR|BL|BR");

		if (Config)
		{
			Meta.PhysicsProfileId = Config->PhysicsProfile.ProfileId.ToString();
			Meta.HullMassKg = Config->PhysicsProfile.HullMassKg;
		}
		else if (SampleDrone)
		{
			Meta.PhysicsProfileId = SampleDrone->PhysicsProfile.ProfileId.ToString();
			Meta.HullMassKg = SampleDrone->GetHullMassKg();
		}

		Meta.EngineVersion = FEngineVersion::Current().ToString();
		Meta.TrainingPhase = PhaseName;
		Meta.SavedTimestampIso = FDateTime::UtcNow().ToIso8601();
		Meta.ObservationLabels = DroneSchemaConstants::GetObservationLabels();
		return Meta;
	}

	bool WriteCheckpointMetadata(const FString& SnapshotDir, const FDroneCheckpointMetadata& Meta)
	{
		IFileManager::Get().MakeDirectory(*SnapshotDir, true);
		const FString MetaPath = SnapshotDir / MetadataFileName;

		TSharedRef<FJsonObject> Root = MakeShared<FJsonObject>();
		Root->SetNumberField(TEXT("observation_schema_version"), Meta.ObservationSchemaVersion);
		Root->SetNumberField(TEXT("action_schema_version"), Meta.ActionSchemaVersion);
		Root->SetNumberField(TEXT("observation_dim"), Meta.ObservationDim);
		Root->SetNumberField(TEXT("action_dim"), Meta.ActionDim);
		Root->SetStringField(TEXT("action_contract"), Meta.ActionContract);
		Root->SetStringField(TEXT("thruster_slot_order"), Meta.ThrusterSlotOrder);
		Root->SetStringField(TEXT("physics_profile_id"), Meta.PhysicsProfileId);
		Root->SetNumberField(TEXT("hull_mass_kg"), Meta.HullMassKg);
		Root->SetStringField(TEXT("engine_version"), Meta.EngineVersion);
		Root->SetStringField(TEXT("training_phase"), Meta.TrainingPhase);
		Root->SetStringField(TEXT("saved_timestamp_utc"), Meta.SavedTimestampIso);

		TArray<TSharedPtr<FJsonValue>> LabelsArr;
		for (const FString& Label : Meta.ObservationLabels)
		{
			LabelsArr.Add(MakeShared<FJsonValueString>(Label));
		}
		Root->SetArrayField(TEXT("observation_labels"), LabelsArr);

		FString OutJson;
		TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&OutJson);
		if (!FJsonSerializer::Serialize(Root, Writer))
		{
			return false;
		}
		return FFileHelper::SaveStringToFile(OutJson, *MetaPath, FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
	}

	bool ReadCheckpointMetadata(const FString& SnapshotDir, FDroneCheckpointMetadata& OutMeta)
	{
		const FString MetaPath = SnapshotDir / MetadataFileName;
		if (!FPaths::FileExists(MetaPath))
		{
			return false;
		}

		FString JsonStr;
		if (!FFileHelper::LoadFileToString(JsonStr, *MetaPath))
		{
			return false;
		}

		TSharedPtr<FJsonObject> Root;
		TSharedRef<TJsonReader<>> Reader = TJsonReaderFactory<>::Create(JsonStr);
		if (!FJsonSerializer::Deserialize(Reader, Root) || !Root.IsValid())
		{
			return false;
		}

		OutMeta.ObservationSchemaVersion = Root->GetIntegerField(TEXT("observation_schema_version"));
		OutMeta.ActionSchemaVersion = Root->GetIntegerField(TEXT("action_schema_version"));
		OutMeta.ObservationDim = Root->GetIntegerField(TEXT("observation_dim"));
		OutMeta.ActionDim = Root->GetIntegerField(TEXT("action_dim"));
		OutMeta.ActionContract = Root->GetStringField(TEXT("action_contract"));
		OutMeta.ThrusterSlotOrder = Root->GetStringField(TEXT("thruster_slot_order"));
		OutMeta.PhysicsProfileId = Root->GetStringField(TEXT("physics_profile_id"));
		OutMeta.HullMassKg = static_cast<float>(Root->GetNumberField(TEXT("hull_mass_kg")));
		OutMeta.EngineVersion = Root->GetStringField(TEXT("engine_version"));
		OutMeta.TrainingPhase = Root->GetStringField(TEXT("training_phase"));
		OutMeta.SavedTimestampIso = Root->GetStringField(TEXT("saved_timestamp_utc"));

		OutMeta.ObservationLabels.Reset();
		const TArray<TSharedPtr<FJsonValue>>* LabelsPtr = nullptr;
		if (Root->TryGetArrayField(TEXT("observation_labels"), LabelsPtr) && LabelsPtr)
		{
			for (const TSharedPtr<FJsonValue>& Val : *LabelsPtr)
			{
				if (Val.IsValid())
				{
					OutMeta.ObservationLabels.Add(Val->AsString());
				}
			}
		}
		return true;
	}

	bool ValidateMetadataCompatibility(
		const FDroneCheckpointMetadata& Found,
		const FDroneCheckpointMetadata& Expected,
		FString& OutMismatchReason)
	{
		if (Found.ObservationSchemaVersion != Expected.ObservationSchemaVersion)
		{
			OutMismatchReason = FString::Printf(TEXT("ObservationSchemaVersion mismatch (%d != %d)"),
				Found.ObservationSchemaVersion, Expected.ObservationSchemaVersion);
			return false;
		}
		if (Found.ActionSchemaVersion != Expected.ActionSchemaVersion)
		{
			OutMismatchReason = FString::Printf(TEXT("ActionSchemaVersion mismatch (%d != %d)"),
				Found.ActionSchemaVersion, Expected.ActionSchemaVersion);
			return false;
		}
		if (Found.ObservationDim != Expected.ObservationDim || Found.ActionDim != Expected.ActionDim)
		{
			OutMismatchReason = FString::Printf(TEXT("Dimension mismatch (Obs %d/%d, Act %d/%d)"),
				Found.ObservationDim, Expected.ObservationDim, Found.ActionDim, Expected.ActionDim);
			return false;
		}
		if (!Found.ActionContract.Equals(Expected.ActionContract, ESearchCase::CaseSensitive))
		{
			OutMismatchReason = FString::Printf(TEXT("ActionContract mismatch ('%s' != '%s')"),
				*Found.ActionContract, *Expected.ActionContract);
			return false;
		}
		if (!Found.ThrusterSlotOrder.Equals(Expected.ThrusterSlotOrder, ESearchCase::CaseSensitive))
		{
			OutMismatchReason = FString::Printf(TEXT("ThrusterSlotOrder mismatch ('%s' != '%s')"),
				*Found.ThrusterSlotOrder, *Expected.ThrusterSlotOrder);
			return false;
		}
		if (!Found.PhysicsProfileId.Equals(Expected.PhysicsProfileId, ESearchCase::CaseSensitive))
		{
			OutMismatchReason = FString::Printf(TEXT("PhysicsProfileId mismatch ('%s' != '%s')"),
				*Found.PhysicsProfileId, *Expected.PhysicsProfileId);
			return false;
		}
		if (FMath::Abs(Found.HullMassKg - Expected.HullMassKg) > 0.05f)
		{
			OutMismatchReason = FString::Printf(TEXT("HullMassKg mismatch (%.2f != %.2f)"),
				Found.HullMassKg, Expected.HullMassKg);
			return false;
		}
		return true;
	}

	static bool CheckSnapshotCompatibility(
		const FString& SnapshotDir,
		const FDroneCheckpointMetadata& ExpectedMeta,
		bool bAllowIncompatibleLoad,
		FString& OutStatus)
	{
		FDroneCheckpointMetadata FoundMeta;
		if (!ReadCheckpointMetadata(SnapshotDir, FoundMeta))
		{
			if (!bAllowIncompatibleLoad)
			{
				OutStatus = FString::Printf(
					TEXT("No schema_metadata.json in '%s'. Refusing blind load; cold start required."),
					*SnapshotDir);
				return false;
			}
			OutStatus = TEXT("Metadata missing; allowed by override.");
			return true;
		}

		FString Mismatch;
		if (!ValidateMetadataCompatibility(FoundMeta, ExpectedMeta, Mismatch))
		{
			if (!bAllowIncompatibleLoad)
			{
				OutStatus = FString::Printf(
					TEXT("Incompatible checkpoint in '%s': %s. Refusing load; cold start required."),
					*SnapshotDir, *Mismatch);
				return false;
			}
			OutStatus = FString::Printf(TEXT("Incompatible (%s), forced by override."), *Mismatch);
			return true;
		}

		OutStatus = FString::Printf(TEXT("Compatible (v%d/%d, %s)"),
			FoundMeta.ObservationSchemaVersion, FoundMeta.ActionSchemaVersion, *FoundMeta.PhysicsProfileId);
		return true;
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

	bool TryPreloadCompatiblePolicyAsset(
		ULearningAgentsNeuralNetwork* PolicyAsset,
		const FString& SnapshotDir,
		const FDroneCheckpointMetadata& ExpectedMeta,
		bool bAllowIncompatibleLoad,
		FString& OutStatus)
	{
		const FString PolicySnapshotPath = SnapshotDir / TEXT("PolicyNet.onnx");
		if (!FPaths::FileExists(PolicySnapshotPath))
		{
			OutStatus = FString::Printf(TEXT("No PolicyNet.onnx at '%s' (fresh start)."), *PolicySnapshotPath);
			return false;
		}

		if (!CheckSnapshotCompatibility(SnapshotDir, ExpectedMeta, bAllowIncompatibleLoad, OutStatus))
		{
			UE_LOG(LogTemp, Warning, TEXT("[CheckpointLoader] %s"), *OutStatus);
			return false;
		}

		if (!PolicyAsset || !PolicyAsset->NeuralNetworkData)
		{
			OutStatus += TEXT(" | Preload skipped (NeuralNetworkData null; will apply post-setup if compatible).");
			return false;
		}

		if (TryLoadSnapshotIntoNetwork(PolicyAsset, PolicySnapshotPath))
		{
			OutStatus += FString::Printf(TEXT(" | Loaded PolicyNet.onnx from '%s'"), *PolicySnapshotPath);
			return true;
		}
		return false;
	}

	bool TryPreloadCompatibleCriticAsset(
		ULearningAgentsNeuralNetwork* CriticAsset,
		const FString& SnapshotDir,
		const FDroneCheckpointMetadata& ExpectedMeta,
		bool bAllowIncompatibleLoad,
		FString& OutStatus)
	{
		const FString CriticSnapshotPath = SnapshotDir / TEXT("CriticNet.onnx");
		if (!FPaths::FileExists(CriticSnapshotPath))
		{
			OutStatus = FString::Printf(TEXT("No CriticNet.onnx at '%s'."), *CriticSnapshotPath);
			return false;
		}

		if (!CheckSnapshotCompatibility(SnapshotDir, ExpectedMeta, bAllowIncompatibleLoad, OutStatus))
		{
			UE_LOG(LogTemp, Warning, TEXT("[CheckpointLoader] %s"), *OutStatus);
			return false;
		}

		if (!CriticAsset || !CriticAsset->NeuralNetworkData)
		{
			OutStatus += TEXT(" | Critic preload skipped (NeuralNetworkData null).");
			return false;
		}

		return TryLoadSnapshotIntoNetwork(CriticAsset, CriticSnapshotPath);
	}

	void ApplyDiskSnapshotsToLivePolicy(
		ULearningAgentsPolicy* Policy,
		const FString& SnapshotDir,
		const FDroneCheckpointMetadata& ExpectedMeta,
		bool bAllowIncompatibleLoad)
	{
		if (!Policy)
		{
			return;
		}

		FString CompatStatus;
		if (!CheckSnapshotCompatibility(SnapshotDir, ExpectedMeta, bAllowIncompatibleLoad, CompatStatus))
		{
			UE_LOG(LogTemp, Warning, TEXT("[CheckpointLoader] Skipping live policy snapshot hydration: %s"), *CompatStatus);
			return;
		}

		auto LoadNamed = [&SnapshotDir](ULearningAgentsNeuralNetwork* Net, const TCHAR* FileName, const TCHAR* Label)
		{
			if (!Net)
			{
				return;
			}
			const FString Path = SnapshotDir / FileName;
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

	void ApplyDiskSnapshotsToLivePolicy(ULearningAgentsPolicy* Policy)
	{
		FDroneCheckpointMetadata DefaultMeta;
		ApplyDiskSnapshotsToLivePolicy(Policy, GetDroneTrainingSnapshotDirectory(), DefaultMeta, false);
	}

	void ApplyDiskSnapshotToLiveCritic(
		ULearningAgentsCritic* Critic,
		const FString& SnapshotDir,
		const FDroneCheckpointMetadata& ExpectedMeta,
		bool bAllowIncompatibleLoad)
	{
		if (!Critic)
		{
			return;
		}

		FString CompatStatus;
		if (!CheckSnapshotCompatibility(SnapshotDir, ExpectedMeta, bAllowIncompatibleLoad, CompatStatus))
		{
			UE_LOG(LogTemp, Warning, TEXT("[CheckpointLoader] Skipping live critic snapshot hydration: %s"), *CompatStatus);
			return;
		}

		ULearningAgentsNeuralNetwork* Live = Critic->GetCriticNetworkAsset();
		const FString Path = SnapshotDir / TEXT("CriticNet.onnx");
		if (TryLoadSnapshotIntoNetwork(Live, Path))
		{
			UE_LOG(LogTemp, Warning, TEXT("DroneLearningPolicyInit: loaded Critic snapshot: %s"), *Path);
		}
	}

	void ApplyDiskSnapshotToLiveCritic(ULearningAgentsCritic* Critic)
	{
		FDroneCheckpointMetadata DefaultMeta;
		ApplyDiskSnapshotToLiveCritic(Critic, GetDroneTrainingSnapshotDirectory(), DefaultMeta, false);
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

	FLearningAgentsPolicySettings MakeDronePolicySettings()
	{
		FLearningAgentsPolicySettings Settings;
		Settings.HiddenLayerNum = 3;     // engine default is 1 — too shallow for 12-actuator attitude + navigation control
		Settings.HiddenLayerSize = 256;
		Settings.MemoryCell = ELearningAgentsMemoryCell::LearningAgentsGRU; // recurrent: helps infer failures / target motion
		Settings.MemoryStateSize = 64;
		Settings.ActivationFunction = ELearningAgentsActivationFunction::ELU;
		return Settings;
	}

	FLearningAgentsCriticSettings MakeDroneCriticSettings()
	{
		FLearningAgentsCriticSettings Settings;
		Settings.HiddenLayerNum = 3;
		Settings.HiddenLayerSize = 256;
		Settings.ActivationFunction = ELearningAgentsActivationFunction::ELU;
		return Settings;
	}

	namespace
	{
		int32 GetMemoryStateSize(const FLearningAgentsPolicySettings& PolicySettings)
		{
			return PolicySettings.MemoryCell == ELearningAgentsMemoryCell::NoMemoryCell ? 0 : PolicySettings.MemoryStateSize;
		}
	}

	bool IsPolicyAssetCompatible(
		const ULearningAgentsNeuralNetwork* PolicyAsset,
		const ULearningAgentsInteractor* Interactor,
		const FLearningAgentsPolicySettings& PolicySettings)
	{
		if (!PolicyAsset || !PolicyAsset->NeuralNetworkData || PolicyAsset->NeuralNetworkData->IsEmpty() || !Interactor)
		{
			return false;
		}

		// Mirrors ULearningAgentsPolicy::SetupPolicy (UE 5.7) policy compatibility hash.
		const int32 MemoryStateSize = GetMemoryStateSize(PolicySettings);
		const int32 ObservationEncodedVectorSize = Interactor->GetObservationEncodedVectorSize();
		const int32 ActionEncodedVectorSize = Interactor->GetActionEncodedVectorSize();
		const int32 PolicyHashData[3] = { MemoryStateSize, ObservationEncodedVectorSize, ActionEncodedVectorSize };
		const int32 ExpectedHash = static_cast<int32>(CityHash32(reinterpret_cast<const char*>(PolicyHashData), 3 * sizeof(int32)));

		return PolicyAsset->NeuralNetworkData->GetCompatibilityHash() == ExpectedHash
			&& PolicyAsset->NeuralNetworkData->GetInputSize() == ObservationEncodedVectorSize + MemoryStateSize
			&& PolicyAsset->NeuralNetworkData->GetOutputSize() == ActionEncodedVectorSize + MemoryStateSize;
	}

	bool IsCriticAssetCompatible(
		const ULearningAgentsNeuralNetwork* CriticAsset,
		const ULearningAgentsInteractor* Interactor,
		const FLearningAgentsPolicySettings& PolicySettings)
	{
		if (!CriticAsset || !CriticAsset->NeuralNetworkData || CriticAsset->NeuralNetworkData->IsEmpty() || !Interactor)
		{
			return false;
		}

		// Mirrors ULearningAgentsCritic::SetupCritic (UE 5.7) critic compatibility hash.
		const int32 MemoryStateSize = GetMemoryStateSize(PolicySettings);
		const int32 ObservationEncodedVectorSize = Interactor->GetObservationEncodedVectorSize();
		const int32 CriticHashData[2] = { MemoryStateSize, ObservationEncodedVectorSize };
		const int32 ExpectedHash = static_cast<int32>(CityHash32(reinterpret_cast<const char*>(CriticHashData), 2 * sizeof(int32)));

		return CriticAsset->NeuralNetworkData->GetCompatibilityHash() == ExpectedHash;
	}
}
