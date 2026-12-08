#pragma once

#include "CoreMinimal.h"
#include "Components/ActorComponent.h"
#include "DroneTelemetryTypes.h"
#include "DroneTelemetrySamplerComponent.generated.h"

/**
 * Samples authoritative drone telemetry at a fixed cadence (default 10 Hz),
 * stores bounded ring buffers for UI plotting, and optionally exports CSV/JSON to Saved/DroneTelemetry/<RunId>/.
 */
UCLASS(ClassGroup=(Custom), BlueprintType, Blueprintable, meta=(BlueprintSpawnableComponent))
class MYPROJECT_API UDroneTelemetrySamplerComponent : public UActorComponent
{
	GENERATED_BODY()

public:
	UDroneTelemetrySamplerComponent();

	virtual void BeginPlay() override;
	virtual void EndPlay(const EEndPlayReason::Type EndPlayReason) override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

	/** Target sampling frequency in Hz (default 10 Hz for dashboard; raise only for short physics captures). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Telemetry", meta = (ClampMin = "1.0", ClampMax = "60.0"))
	float SampleRateHz = 10.f;

	/** Maximum frames held in the live UI ring buffer (600 = 60s at 10 Hz). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Telemetry", meta = (ClampMin = "50", ClampMax = "6000"))
	int32 RingBufferCapacity = 600;

	/** Independent of UI visibility: when true, streams CSV/JSON files under Saved/DroneTelemetry/<RunId>/. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Telemetry|Export")
	bool bRecordingEnabled = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Telemetry|Export")
	bool bPaused = false;

	UFUNCTION(BlueprintCallable, Category = "Telemetry|Export")
	void StartRecording(const FString& OptionalRunId = TEXT(""));

	UFUNCTION(BlueprintCallable, Category = "Telemetry|Export")
	void StopAndFlushRecording();

	UFUNCTION(BlueprintCallable, Category = "Telemetry")
	void ClearBuffers();

	UFUNCTION(BlueprintPure, Category = "Telemetry")
	bool IsRecording() const { return bRecordingEnabled; }

	UFUNCTION(BlueprintPure, Category = "Telemetry")
	FString GetActiveOutputDirectory() const { return ActiveOutputDir; }

	const FDroneTelemetryRingBuffer& GetFrameBuffer() const { return FrameBuffer; }
	const TArray<FDroneEpisodeSummaryRecord>& GetEpisodeHistory() const { return EpisodeHistory; }
	const TArray<FDroneDisturbanceEventRecord>& GetDisturbanceEvents() const { return DisturbanceEvents; }
	const FDroneTelemetrySnapshot* GetLatestSnapshot() const { return FrameBuffer.GetLatest(); }

	/** Forces an immediate snapshot sample (useful in tests or calibration). */
	FDroneTelemetrySnapshot SampleNow();

private:
	void FlushPendingCsvLines();
	void RecordTransitionEvents(const FDroneTelemetrySnapshot& Snap);

	FDroneTelemetryRingBuffer FrameBuffer;
	TArray<FDroneEpisodeSummaryRecord> EpisodeHistory;
	TArray<FDroneDisturbanceEventRecord> DisturbanceEvents;

	static constexpr int32 MaxEpisodeHistory = 300;
	static constexpr int32 MaxDisturbanceEvents = 300;

	double RunStartWorldTimeSec = 0.0;
	float SampleAccumulatorSec = 0.f;
	int64 SampleSeq = 0;

	int32 LastSeenEpisodeIndex = -1;
	FName LastSeenDisturbanceType = NAME_None;
	float LastSeenDisturbanceTime = -1.f;
	bool LastSeenRecovered = false;

	FString ActiveRunId;
	FString ActiveOutputDir;
	bool bMetadataWritten = false;
	FString PendingFrameCsv;
	FString PendingEpisodeCsv;
};
