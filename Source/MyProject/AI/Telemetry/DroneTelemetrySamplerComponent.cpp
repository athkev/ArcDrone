#include "DroneTelemetrySamplerComponent.h"
#include "MyProject/AI/Drone/DronePawn.h"
#include "Engine/World.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"

UDroneTelemetrySamplerComponent::UDroneTelemetrySamplerComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.bStartWithTickEnabled = true;
}

void UDroneTelemetrySamplerComponent::BeginPlay()
{
	Super::BeginPlay();
	FrameBuffer.SetCapacity(RingBufferCapacity);
	RunStartWorldTimeSec = GetWorld() ? GetWorld()->GetTimeSeconds() : 0.0;

	if (bRecordingEnabled)
	{
		StartRecording();
	}
}

void UDroneTelemetrySamplerComponent::EndPlay(const EEndPlayReason::Type EndPlayReason)
{
	if (bRecordingEnabled)
	{
		StopAndFlushRecording();
	}
	Super::EndPlay(EndPlayReason);
}

void UDroneTelemetrySamplerComponent::StartRecording(const FString& OptionalRunId)
{
	ActiveRunId = OptionalRunId.IsEmpty()
		? FDateTime::Now().ToString(TEXT("%Y%m%d_%H%M%S"))
		: OptionalRunId;
	ActiveOutputDir = FPaths::ProjectSavedDir() / TEXT("DroneTelemetry") / ActiveRunId;
	IFileManager::Get().MakeDirectory(*ActiveOutputDir, true);

	bRecordingEnabled = true;
	bMetadataWritten = false;
	PendingFrameCsv = FDroneTelemetryBuilderAndExporter::BuildFramesCsvHeader();
	PendingEpisodeCsv = FDroneTelemetryBuilderAndExporter::BuildEpisodesCsvHeader();

	FFileHelper::SaveStringToFile(PendingFrameCsv, *(ActiveOutputDir / TEXT("frames.csv")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
	FFileHelper::SaveStringToFile(PendingEpisodeCsv, *(ActiveOutputDir / TEXT("episodes.csv")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
	PendingFrameCsv.Reset();
	PendingEpisodeCsv.Reset();
}

void UDroneTelemetrySamplerComponent::StopAndFlushRecording()
{
	FlushPendingCsvLines();
	if (!ActiveOutputDir.IsEmpty())
	{
		FDroneTelemetryBuilderAndExporter::WriteEventsJson(ActiveOutputDir, DisturbanceEvents);
	}
	bRecordingEnabled = false;
}

void UDroneTelemetrySamplerComponent::ClearBuffers()
{
	FrameBuffer.Clear();
	EpisodeHistory.Reset();
	DisturbanceEvents.Reset();
}

void UDroneTelemetrySamplerComponent::TickComponent(
	float DeltaTime,
	ELevelTick TickType,
	FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	if (bPaused)
	{
		return;
	}

	const float Interval = 1.f / FMath::Clamp(SampleRateHz, 1.f, 60.f);
	SampleAccumulatorSec += DeltaTime;
	if (SampleAccumulatorSec < Interval)
	{
		return;
	}
	SampleAccumulatorSec -= Interval;

	SampleNow();

	if (bRecordingEnabled && PendingFrameCsv.Len() > 8192)
	{
		FlushPendingCsvLines();
	}
}

FDroneTelemetrySnapshot UDroneTelemetrySamplerComponent::SampleNow()
{
	const ADronePawn* Drone = Cast<ADronePawn>(GetOwner());
	const FDroneTelemetrySnapshot Snap = FDroneTelemetryBuilderAndExporter::CaptureSnapshot(
		Drone, RunStartWorldTimeSec, SampleSeq++);

	FrameBuffer.Push(Snap);
	RecordTransitionEvents(Snap);

	if (bRecordingEnabled && !ActiveOutputDir.IsEmpty())
	{
		if (!bMetadataWritten)
		{
			FDroneTelemetryBuilderAndExporter::WriteMetadataJson(ActiveOutputDir, ActiveRunId, Snap, SampleRateHz);
			bMetadataWritten = true;
		}
		PendingFrameCsv += FDroneTelemetryBuilderAndExporter::FormatSnapshotAsCsvRow(Snap);
	}

	return Snap;
}

void UDroneTelemetrySamplerComponent::RecordTransitionEvents(const FDroneTelemetrySnapshot& Snap)
{
	if (LastSeenEpisodeIndex >= 0 && Snap.EpisodeIndex > LastSeenEpisodeIndex)
	{
		FDroneEpisodeSummaryRecord Ep;
		Ep.EpisodeIndex = Snap.EpisodeIndex;
		Ep.TerminationReason = Snap.LastTerminationReason;
		Ep.EpisodeReward = Snap.EpisodeReward;
		Ep.RollingMeanReward = Snap.RollingMeanReward;
		Ep.RollingSuccessRate = Snap.RollingSuccessRate;
		Ep.DurationSec = Snap.EpisodeTimeSec;
		Ep.DisturbanceType = LastSeenDisturbanceType;
		Ep.RecoveryDurationSec = Snap.RecoveryDurationSec;
		Ep.bRecovered = Snap.bRecoveredFromDisturbance;

		EpisodeHistory.Add(Ep);
		if (EpisodeHistory.Num() > MaxEpisodeHistory)
		{
			EpisodeHistory.RemoveAt(0);
		}
		if (bRecordingEnabled)
		{
			PendingEpisodeCsv += FDroneTelemetryBuilderAndExporter::FormatEpisodeAsCsvRow(Ep);
		}
	}
	LastSeenEpisodeIndex = Snap.EpisodeIndex;

	if (Snap.ActiveDisturbanceType != NAME_None &&
		(Snap.ActiveDisturbanceType != LastSeenDisturbanceType || FMath::Abs(Snap.DisturbanceTimestampSec - LastSeenDisturbanceTime) > 0.05f))
	{
		FDroneDisturbanceEventRecord Ev;
		Ev.TimestampSec = Snap.TimestampSec;
		Ev.EpisodeIndex = Snap.EpisodeIndex;
		Ev.EventType = Snap.ActiveDisturbanceType;
		if (Snap.DisturbanceSlotIndex >= 0 && Snap.DisturbanceSlotIndex < Snap.Thrusters.Num())
		{
			Ev.SlotShortName = Snap.Thrusters[Snap.DisturbanceSlotIndex].SlotShortName;
			Ev.AssemblyWorldPosCm = Snap.Thrusters[Snap.DisturbanceSlotIndex].DebrisWorldPosCm;
		}
		Ev.InheritedPointVelCmS = Snap.BodyLocalVelCmS;
		Ev.RecoveryDurationSec = Snap.RecoveryDurationSec;
		Ev.bRecovered = Snap.bRecoveredFromDisturbance;

		DisturbanceEvents.Add(Ev);
		if (DisturbanceEvents.Num() > MaxDisturbanceEvents)
		{
			DisturbanceEvents.RemoveAt(0);
		}
	}
	else if (Snap.bRecoveredFromDisturbance && !LastSeenRecovered && DisturbanceEvents.Num() > 0)
	{
		DisturbanceEvents.Last().bRecovered = true;
		DisturbanceEvents.Last().RecoveryDurationSec = Snap.RecoveryDurationSec;
	}

	LastSeenDisturbanceType = Snap.ActiveDisturbanceType;
	LastSeenDisturbanceTime = Snap.DisturbanceTimestampSec;
	LastSeenRecovered = Snap.bRecoveredFromDisturbance;
}

void UDroneTelemetrySamplerComponent::FlushPendingCsvLines()
{
	if (ActiveOutputDir.IsEmpty())
	{
		return;
	}

	if (!PendingFrameCsv.IsEmpty())
	{
		FFileHelper::SaveStringToFile(
			PendingFrameCsv,
			*(ActiveOutputDir / TEXT("frames.csv")),
			FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,
			&IFileManager::Get(),
			FILEWRITE_Append);
		PendingFrameCsv.Reset();
	}

	if (!PendingEpisodeCsv.IsEmpty())
	{
		FFileHelper::SaveStringToFile(
			PendingEpisodeCsv,
			*(ActiveOutputDir / TEXT("episodes.csv")),
			FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM,
			&IFileManager::Get(),
			FILEWRITE_Append);
		PendingEpisodeCsv.Reset();
	}
}
