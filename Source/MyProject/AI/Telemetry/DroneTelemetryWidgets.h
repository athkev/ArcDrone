#pragma once

#include "CoreMinimal.h"
#include "Components/Widget.h"
#include "Blueprint/UserWidget.h"
#include "DroneTelemetryTypes.h"
#include "DroneTelemetryWidgets.generated.h"

class UDroneTelemetrySamplerComponent;
class UTextBlock;
class UButton;
class UVerticalBox;
class UHorizontalBox;
class ADronePawn;

struct MYPROJECT_API FDroneGraphSeries
{
	FString Label;
	FLinearColor Color = FLinearColor::White;
	TArray<FVector2D> Points; // X = relative time (s), Y = value
};

/**
 * Custom Slate-painted schematic widget projecting real physics-body-local mount coordinates,
 * COM, collision envelope, commanded vs applied thrust vectors, gimbal angles, sensor rays,
 * target/heading vectors, and detached debris positions.
 */
UCLASS()
class MYPROJECT_API UDroneSchematicWidget : public UWidget
{
	GENERATED_BODY()

public:
	void SetSnapshot(const FDroneTelemetrySnapshot& InSnapshot);
	void SetSideView(bool bInSideView);
	void SetShowSensorRays(bool bInShow);
	void SetViewHalfExtentCm(float InExtentCm);

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Telemetry|Schematic")
	bool bSideView = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Telemetry|Schematic")
	bool bShowSensorRays = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Telemetry|Schematic", meta = (ClampMin = "100.0"))
	float ViewHalfExtentCm = 280.f;

protected:
	virtual TSharedRef<SWidget> RebuildWidget() override;
	virtual void ReleaseSlateResources(bool bReleaseChildren) override;

private:
	FDroneTelemetrySnapshot CachedSnapshot;
	TSharedPtr<class SDroneSchematicLeaf> SlateSchematic;
};

/**
 * Lightweight multi-series Slate time-series graph widget with labeled axes, units,
 * selectable time window, and disturbance event markers.
 */
UCLASS()
class MYPROJECT_API UDroneTimeSeriesGraphWidget : public UWidget
{
	GENERATED_BODY()

public:
	void ConfigureGraph(const FString& InTitle, const FString& InUnitLabel, float InTimeWindowSec, bool bInAutoRange = true, float InMinY = -1.f, float InMaxY = 1.f);
	void SetSeriesData(const TArray<FDroneGraphSeries>& InSeries, const TArray<double>& InEventMarkerTimesSec);

protected:
	virtual TSharedRef<SWidget> RebuildWidget() override;
	virtual void ReleaseSlateResources(bool bReleaseChildren) override;

private:
	FString Title;
	FString UnitLabel;
	float TimeWindowSec = 30.f;
	bool bAutoRange = true;
	float FixedMinY = -1.f;
	float FixedMaxY = 1.f;
	TArray<FDroneGraphSeries> Series;
	TArray<double> EventMarkersSec;
	TSharedPtr<class SDroneGraphLeaf> SlateGraph;
};

/**
 * Portfolio-ready UMG telemetry dashboard built programmatically in C++ from the shared
 * FDroneTelemetrySnapshot pipeline. Supports Clean Demo vs Developer mode, show/hide toggle,
 * 10/30/60s time windows, pause/clear, and CSV/JSON recording toggle.
 */
UCLASS(BlueprintType, Blueprintable)
class MYPROJECT_API UDroneTelemetryDashboardWidget : public UUserWidget
{
	GENERATED_BODY()

public:
	UFUNCTION(BlueprintCallable, Category = "Telemetry|Dashboard")
	void BindToDrone(ADronePawn* InDrone);

	UFUNCTION(BlueprintCallable, Category = "Telemetry|Dashboard")
	void SetDashboardVisible(bool bVisible);

	UFUNCTION(BlueprintCallable, Category = "Telemetry|Dashboard")
	void ToggleDashboardVisibility();

	UFUNCTION(BlueprintCallable, Category = "Telemetry|Dashboard")
	void SetDeveloperMode(bool bEnableDev);

	UFUNCTION(BlueprintCallable, Category = "Telemetry|Dashboard")
	void SetTimeWindowSeconds(float InWindowSec);

protected:
	virtual TSharedRef<SWidget> RebuildWidget() override;
	virtual void NativeConstruct() override;
	virtual void NativeDestruct() override;

private:
	void RefreshDashboardFromSampler();
	void UpdateGraphsFromBuffer(const FDroneTelemetrySnapshot& Latest);
	FString FormatStatusBadge(EDroneSlotOperationalStatus Status) const;

	UFUNCTION() void OnClickedToggleMode();
	UFUNCTION() void OnClickedToggleView();
	UFUNCTION() void OnClickedCycleWindow();
	UFUNCTION() void OnClickedPause();
	UFUNCTION() void OnClickedClear();
	UFUNCTION() void OnClickedRecord();
	UFUNCTION() void OnClickedHide();

	UPROPERTY(Transient)
	TWeakObjectPtr<ADronePawn> TargetDrone;

	UPROPERTY(Transient)
	TWeakObjectPtr<UDroneTelemetrySamplerComponent> BoundSampler;

	UPROPERTY(Transient) UTextBlock* HeaderSummaryText = nullptr;
	UPROPERTY(Transient) UTextBlock* ModeButtonText = nullptr;
	UPROPERTY(Transient) UTextBlock* ViewButtonText = nullptr;
	UPROPERTY(Transient) UTextBlock* WindowButtonText = nullptr;
	UPROPERTY(Transient) UTextBlock* PauseButtonText = nullptr;
	UPROPERTY(Transient) UTextBlock* RecordButtonText = nullptr;

	UPROPERTY(Transient) UDroneSchematicWidget* SchematicWidget = nullptr;
	UPROPERTY(Transient) TArray<UTextBlock*> MotorTableRows;
	UPROPERTY(Transient) UTextBlock* AIBTPanelText = nullptr;
	UPROPERTY(Transient) UTextBlock* TrainingRecoveryText = nullptr;
	UPROPERTY(Transient) UTextBlock* DeveloperDiagnosticsText = nullptr;

	UPROPERTY(Transient) UDroneTimeSeriesGraphWidget* SpeedAndVelGraph = nullptr;
	UPROPERTY(Transient) UDroneTimeSeriesGraphWidget* AttitudeGraph = nullptr;
	UPROPERTY(Transient) UDroneTimeSeriesGraphWidget* AngVelGraph = nullptr;
	UPROPERTY(Transient) UDroneTimeSeriesGraphWidget* ThrottleGraph = nullptr;
	UPROPERTY(Transient) UDroneTimeSeriesGraphWidget* GimbalGraph = nullptr;
	UPROPERTY(Transient) UDroneTimeSeriesGraphWidget* PitchGimbalGraph = nullptr;
	UPROPERTY(Transient) UDroneTimeSeriesGraphWidget* TrainingRewardGraph = nullptr;

	FTimerHandle RefreshTimerHandle;
	bool bDeveloperMode = false;
	bool bDashboardShown = true;
	float ActiveTimeWindowSec = 30.f;
};
