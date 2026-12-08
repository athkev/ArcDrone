#pragma once

#include "CoreMinimal.h"
#include "GameFramework/PawnMovementComponent.h"
#include "ThrusterComponent.h"
#include "DroneControlContract.h"
#include "DroneMovementComponent.generated.h"

USTRUCT(BlueprintType)
struct FDroneThrusterState
{
	GENERATED_BODY()

	UPROPERTY(Transient)
	EDroneThrusterSlot SlotId = EDroneThrusterSlot::Auto;

	UPROPERTY(Transient)
	UThrusterComponent* Component = nullptr;

	UPROPERTY(Transient)
	float DesiredThrottle = 0.f;

	UPROPERTY(Transient)
	float DesiredGimbalTarget = 0.f;

	UPROPERTY(Transient)
	float DesiredPitchGimbalTarget = 0.f;

	UPROPERTY(Transient)
	float CurrentThrottle = 0.f;

	UPROPERTY(Transient)
	float CurrentGimbalTarget = 0.f;

	UPROPERTY(Transient)
	float CurrentPitchGimbalTarget = 0.f;

	UPROPERTY(Transient)
	float YawSign = 1.f;

	UPROPERTY(Transient)
	float PitchSign = 1.f;

	UPROPERTY(Transient)
	FVector LastAppliedForceWorld = FVector::ZeroVector;

	UPROPERTY(Transient)
	FVector LastAppliedForceWorldLocation = FVector::ZeroVector;
};

UCLASS(ClassGroup=(Custom), meta=(BlueprintSpawnableComponent))
class MYPROJECT_API UDroneMovementComponent : public UPawnMovementComponent
{
	GENERATED_BODY()

public:
	UDroneMovementComponent();

	virtual void BeginPlay() override;
	virtual void TickComponent(float DeltaTime, enum ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

	/** Register a thruster into its stable physical slot (FL=0, FR=1, BL=2, BR=3). */
	void RegisterThruster(UThrusterComponent* Thruster);

	/** Rebuilds and validates the fixed 4-slot table. Returns true iff all 4 slots are uniquely populated. */
	bool ValidateAndBuildSlotTable();

	UFUNCTION(BlueprintPure, Category = "Drone|Movement")
	bool HasValidFourSlotLayout() const { return bHasValidFourSlotLayout; }

	/** Set desired throttle values [0,1] in fixed slot order (FL, FR, BL, BR). */
	void SetDesiredThrottles(const TArray<float>& Throttles);

	/** Set per-thruster desired yaw/lateral gimbal targets [-1,1] in fixed slot order (FL, FR, BL, BR). */
	void SetDesiredGimbalTargets(const TArray<float>& GimbalTargets);

	/** Set per-thruster desired pitch gimbal targets [-1,1] in fixed slot order (FL, FR, BL, BR). */
	void SetDesiredPitchGimbalTargets(const TArray<float>& PitchGimbalTargets);

	/** Clear explicit gimbal target override to fall back to yaw-based gimbal. */
	void ClearDesiredGimbalTargets();

	/** Set yaw input [-1,1] separate from thrusters. */
	void SetYawInput(float Yaw);

	/** Set pitch gimbal input [-1,1] separate from thrusters. */
	void SetPitchInput(float Pitch);

	/** Prevents AI/Learning Agents action callbacks from overwriting manual test commands. */
	UFUNCTION(BlueprintCallable, Category = "Drone|Movement")
	void SetManualTestOverride(bool bEnable) { bManualTestOverride = bEnable; }

	UFUNCTION(BlueprintPure, Category = "Drone|Movement")
	bool IsManualTestOverrideActive() const { return bManualTestOverride; }

	UFUNCTION(BlueprintCallable, Category = "Drone|Movement")
	virtual void ApplyYawControl(float YawValue);

	/** Resets all transient movement state (throttle to calibrated hover trim, gimbal/yaw to 0) and resets thrusters. */
	void ResetMovementState();

	/** Fixed slot capacity (4). */
	int32 GetThrusterCount() const { return ThrusterStates.Num(); }

	/** Number of populated thruster slots. */
	int32 GetPopulatedThrusterCount() const;

	/** Authoritative slot lookups (FL=0, FR=1, BL=2, BR=3). */
	UThrusterComponent* GetThrusterBySlot(EDroneThrusterSlot Slot) const;
	UThrusterComponent* GetThrusterBySlotIndex(int32 SlotIndex) const;
	bool IsSlotOperational(int32 SlotIndex) const;
	float GetSlotEffectiveAuthority(int32 SlotIndex) const;
	void GetThrusterOperationalStates(TArray<float>& OutAuthorities) const;
	FVector GetSlotLastAppliedForceWorld(int32 SlotIndex) const;

	/** Computes collective hover trim [0.05..0.95] from coupled system mass, gravity, and operational vertical thrust. */
	float ComputeHoverTrimThrottle(bool* bOutHoverFeasible = nullptr) const;

	/** Blueprint-accessible hover trim getter. */
	UFUNCTION(BlueprintPure, Category = "Drone|Movement")
	float GetHoverTrimThrottle(bool& bOutHoverFeasible) const { return ComputeHoverTrimThrottle(&bOutHoverFeasible); }

	/** Signature containing explicit slot IDs and body-local mount coordinates. */
	FString GetThrusterOrderSignature() const;

	/** Returns current interpolated actuator state in fixed thruster-slot order (2-axis). */
	void GetCurrentActuatorState(TArray<float>& OutThrottles, TArray<float>& OutYawGimbals, TArray<float>& OutPitchGimbals) const;
	void GetCurrentActuatorState(TArray<float>& OutThrottles, TArray<float>& OutGimbals) const;

	/** Returns desired actuator state in fixed thruster-slot order (2-axis). */
	void GetDesiredActuatorState(TArray<float>& OutThrottles, TArray<float>& OutYawGimbals, TArray<float>& OutPitchGimbals) const;
	void GetDesiredActuatorState(TArray<float>& OutThrottles, TArray<float>& OutGimbals) const;

	float GetAverageAbsDesiredThrottle() const;
	float GetAverageAbsCurrentThrottle() const;
	float GetAverageAbsDesiredGimbal() const;
	float GetAverageAbsCurrentGimbal() const;
	float GetAverageAbsDesiredPitchGimbal() const;
	float GetAverageAbsCurrentPitchGimbal() const;

	void ResyncDesiredArrays();

	void SetDrawDebugForces(bool bDraw) { bDrawDebugForces = bDraw; }

	double GetLastForceApplicationTimestampSec() const { return LastForceApplicationTimestampSec; }

protected:
	void InitFixedSlotArray();
	UPrimitiveComponent* ResolvePhysicsBody() const;
	void UpdateYawSigns();

	UPROPERTY(Transient)
	TArray<FDroneThrusterState> ThrusterStates;

	bool bHasValidFourSlotLayout = false;
	bool bLoggedLayoutError = false;
	bool bExplicitGimbalTargets = false;
	bool bManualTestOverride = false;
	float DesiredYaw = 0.f;
	float DesiredPitch = 0.f;
	double LastForceApplicationTimestampSec = -1.0;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Debug")
	bool bDrawDebugForces = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Physics")
	float ThrusterInterpSpeed = 40.f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Physics")
	float GimbalInterpSpeed = 50.f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Physics")
	bool bInstantThrusterActuatorResponse = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Physics|Safety")
	bool bEnableAngularRateClamp = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Physics|Safety", meta=(ClampMin="30.0"))
	float MaxYawRateDegPerSec = 320.f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Physics|Safety", meta=(ClampMin="30.0"))
	float MaxPitchRollRateDegPerSec = 180.f;

	void ApplyThrusterForces();

	UPROPERTY(Transient)
	UPrimitiveComponent* RootPrim = nullptr;
};
