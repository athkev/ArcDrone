#pragma once

#include "CoreMinimal.h"
#include "Components/Widget.h"
#include "Blueprint/UserWidget.h"
#include "DroneTelemetryTypes.h"
#include "DroneReelHUD.generated.h"

class ADronePawn;
class SDroneReelHUDLeaf;

/** Everything the reel HUD paints in one frame (built on the game thread, consumed by the Slate leaf). */
struct MYPROJECT_API FDroneReelHUDFrame
{
	FDroneTelemetrySnapshot Snapshot;
	bool bHasDrone = false;

	// Derived flight values
	float SpeedMS = 0.f;
	float AltitudeM = 0.f;
	float DistanceM = 0.f;
	float SignedHeadingErrorDeg = 0.f;
	float TiltDeg = 0.f;
	float RollDeg = 0.f;
	float PitchDeg = 0.f;
	float RollPitchRateDegS = 0.f;
	float HullHealthFraction = 1.f;
	int32 OperationalThrusters = 4;

	// Status chip
	FString StatusText = TEXT("NOMINAL");
	FLinearColor StatusColor = FLinearColor(0.3f, 1.f, 0.55f, 1.f);
	float RecoveringForSec = -1.f;

	// Event toast
	FString ToastText;
	FLinearColor ToastColor = FLinearColor::White;
	float ToastAlpha = 0.f;

	// Sparkline history (X = seconds relative to now, <= 0)
	TArray<FVector2D> DistanceHistory;
	TArray<FVector2D> SpeedHistory;
	TArray<FVector2D> TiltHistory;
	TArray<FVector2D> ThrottleHistory[4];
	float HistoryWindowSec = 10.f;

	// Presentation options
	FString Title;
	FString Subtitle;
	FLinearColor AccentColor = FLinearColor(0.2f, 0.85f, 1.f, 1.f);
	bool bShowThrusterPanel = true;
	bool bShowAttitude = true;
	bool bShowStats = true;
	bool bShowGraphs = true;
	bool bShowToasts = true;
	bool bShowTitle = true;
	float ThrustVectorExaggeration = 3.f;
	float UIScale = 1.f;
};

/** UMG wrapper around the Slate painter (full-screen canvas). */
UCLASS()
class MYPROJECT_API UDroneReelHUDCanvas : public UWidget
{
	GENERATED_BODY()

public:
	void SetFrame(const FDroneReelHUDFrame& InFrame);

protected:
	virtual TSharedRef<SWidget> RebuildWidget() override;
	virtual void ReleaseSlateResources(bool bReleaseChildren) override;

private:
	TSharedPtr<SDroneReelHUDLeaf> SlateLeaf;
	FDroneReelHUDFrame CachedFrame;
};

/**
 * Portfolio / reel overlay: per-thruster throttle rings with yaw/pitch gimbal readouts and thrust-vector arrows,
 * artificial horizon, big flight stats, live sparklines, and automatic event toasts
 * ("THRUSTER FL LOST", "IMPACT", "STABILIZED IN 1.3 s"). Samples the drone every frame for smooth motion.
 * Non-interactive (hit-test invisible) so it never blocks gameplay input.
 */
UCLASS(BlueprintType, Blueprintable)
class MYPROJECT_API UDroneReelHUDWidget : public UUserWidget
{
	GENERATED_BODY()

public:
	/**
	 * One-node setup (Level Blueprint / GameMode BeginPlay): creates the HUD for the first local player and adds it
	 * to the viewport. Drone = null follows whatever drone the camera is viewing (incl. cameras attached to a drone).
	 * WidgetClass lets you pass a Blueprint subclass (e.g. WBP_ReelHUD) with customized defaults.
	 */
	UFUNCTION(BlueprintCallable, Category = "Drone|ReelHUD", meta = (WorldContext = "WorldContextObject"))
	static UDroneReelHUDWidget* ShowReelHUD(UObject* WorldContextObject, ADronePawn* Drone = nullptr,
		TSubclassOf<UDroneReelHUDWidget> WidgetClass = nullptr, int32 ZOrder = 5);

	/** Shows this drone. Pass null to unbind. */
	UFUNCTION(BlueprintCallable, Category = "Drone|ReelHUD")
	void BindToDrone(ADronePawn* InDrone);

	UFUNCTION(BlueprintPure, Category = "Drone|ReelHUD")
	ADronePawn* GetBoundDrone() const { return BoundDrone.Get(); }

	UFUNCTION(BlueprintCallable, Category = "Drone|ReelHUD")
	void SetHUDVisible(bool bVisible);

	UFUNCTION(BlueprintCallable, Category = "Drone|ReelHUD")
	void ToggleHUD();

	/** Shows a custom toast (e.g. from a Level Sequence event when you apply a scripted impulse). Also starts recovery timing. */
	UFUNCTION(BlueprintCallable, Category = "Drone|ReelHUD")
	void NotifyExternalEvent(const FString& Message, FLinearColor Color = FLinearColor(1.f, 0.6f, 0.2f, 1.f), bool bStartRecoveryTimer = true);

	/** Clears sparkline history (e.g. after a cut). */
	UFUNCTION(BlueprintCallable, Category = "Drone|ReelHUD")
	void ClearHistory();

	// --- Binding ---

	/** When true (and no drone is bound or the camera moved), follows whatever drone the local camera is viewing. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Binding")
	bool bAutoBindToViewTarget = true;

	// --- Text & look ---

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Look")
	FString Title = TEXT("AUTONOMOUS VECTORED-THRUST DRONE");

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Look")
	FString Subtitle = TEXT("Reinforcement-learned pilot  |  12-channel control  |  Unreal Learning Agents (PPO)");

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Look")
	FLinearColor AccentColor = FLinearColor(0.2f, 0.85f, 1.f, 1.f);

	/** Global size multiplier for all panels (1 = tuned for 1080p). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Look", meta = (ClampMin = "0.5", ClampMax = "3.0"))
	float UIScale = 1.f;

	/** Visual exaggeration of the top-down thrust-vector arrows (gimbal tilts are small; 3 makes them readable). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Look", meta = (ClampMin = "1.0", ClampMax = "10.0"))
	float ThrustVectorExaggeration = 3.f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Panels")
	bool bShowTitle = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Panels")
	bool bShowThrusterPanel = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Panels")
	bool bShowAttitude = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Panels")
	bool bShowStats = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Panels")
	bool bShowGraphs = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Panels")
	bool bShowEventToasts = true;

	/** Sparkline time window (s). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Panels", meta = (ClampMin = "2.0", ClampMax = "60.0"))
	float GraphWindowSec = 10.f;

	// --- Event detection ---

	/** Recovery is declared once tilt stays below this (deg) ... */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Events", meta = (ClampMin = "1.0"))
	float StableTiltDeg = 15.f;

	/** ... and roll/pitch rate below this (deg/s) ... */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Events", meta = (ClampMin = "1.0"))
	float StableRateDegS = 40.f;

	/** ... continuously for this long (s). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Events", meta = (ClampMin = "0.1"))
	float StableHoldSec = 0.5f;

	/** Seconds a toast stays fully visible before fading out. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD|Events", meta = (ClampMin = "0.5"))
	float ToastHoldSec = 2.5f;

	/** HUD refresh rate (Hz). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ReelHUD", meta = (ClampMin = "10.0", ClampMax = "120.0"))
	float RefreshRateHz = 60.f;

protected:
	virtual TSharedRef<SWidget> RebuildWidget() override;
	virtual void NativeConstruct() override;
	virtual void NativeDestruct() override;

private:
	void RefreshHUD();
	void UpdateAutoBinding();
	void DetectEvents(const FDroneTelemetrySnapshot& Snap, float HullHealth, float NowSec);
	void PushToast(const FString& Text, const FLinearColor& Color, float NowSec);
	void StartRecoveryTimer(float NowSec);
	void ResetEventTracking();

	UPROPERTY(Transient)
	TObjectPtr<UDroneReelHUDCanvas> Canvas = nullptr;

	TWeakObjectPtr<ADronePawn> BoundDrone;
	FTimerHandle RefreshTimerHandle;
	bool bHUDShown = true;
	int64 SampleSeq = 0;
	float LastRefreshWorldSec = -1.f;

	// History ring (time-stamped, trimmed to GraphWindowSec)
	struct FHistorySample
	{
		float TimeSec = 0.f;
		float DistanceM = 0.f;
		float SpeedMS = 0.f;
		float TiltDeg = 0.f;
		float Throttle[4] = { 0.f, 0.f, 0.f, 0.f };
	};
	TArray<FHistorySample> History;

	// Event tracking
	bool bHasPrevSample = false;
	EDroneSlotOperationalStatus PrevSlotStatus[4] = {
		EDroneSlotOperationalStatus::Healthy, EDroneSlotOperationalStatus::Healthy,
		EDroneSlotOperationalStatus::Healthy, EDroneSlotOperationalStatus::Healthy };
	float PrevSlotHealth[4] = { 1.f, 1.f, 1.f, 1.f };
	float PrevHullHealth = -1.f;
	float PrevTrainingDisturbanceTime = -1.f;
	float PrevEpisodeTime = -1.f;

	bool bRecovering = false;
	float RecoveryStartSec = 0.f;
	float StableSinceSec = -1.f;

	FString ToastText;
	FLinearColor ToastColor = FLinearColor::White;
	float ToastStartSec = -100.f;
};
