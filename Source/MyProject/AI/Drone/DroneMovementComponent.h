#pragma once

#include "CoreMinimal.h"
#include "GameFramework/PawnMovementComponent.h"
#include "ThrusterComponent.h"
#include "DroneMovementComponent.generated.h"

USTRUCT(BlueprintType)
struct FDroneThrusterState
{
    GENERATED_BODY()

    UPROPERTY(Transient)
    UThrusterComponent* Component = nullptr;

    UPROPERTY(Transient)
    float DesiredThrottle = 0.f;

    UPROPERTY(Transient)
    float DesiredGimbalTarget = 0.f;

    UPROPERTY(Transient)
    float CurrentThrottle = 0.f;

    UPROPERTY(Transient)
    float CurrentGimbalTarget = 0.f;

    UPROPERTY(Transient)
    float YawSign = 0.f;
};

UCLASS(ClassGroup=(Custom), meta=(BlueprintSpawnableComponent))
class MYPROJECT_API UDroneMovementComponent : public UPawnMovementComponent
{
    GENERATED_BODY()

public:
    UDroneMovementComponent();

    virtual void BeginPlay() override;
    virtual void TickComponent(float DeltaTime, enum ELevelTick TickType, FActorComponentTickFunction *ThisTickFunction) override;

    /** Register a thruster under this movement component */
    void RegisterThruster(UThrusterComponent* Thruster);

    /** Set desired throttle values. Should be called by Pilot or player controller. */
    void SetDesiredThrottles(const TArray<float>& Throttles);

    /** Set per-thruster desired gimbal targets [-1,1]. */
    void SetDesiredGimbalTargets(const TArray<float>& GimbalTargets);

    /** Clear explicit gimbal target override to fall back to yaw-based gimbal. */
    void ClearDesiredGimbalTargets();

    /** Set yaw input [-1,1] separate from thrusters. */
    void SetYawInput(float Yaw);
    
    /** Applies yaw torque to the drone's root body. Virtual to allow override with gimbal-based yaw. */
    UFUNCTION(BlueprintCallable, Category = "Drone|Movement")
    virtual void ApplyYawControl(float YawValue);

    /** Resets all transient movement state (throttle, gimbal, yaw) to zero. */
    void ResetMovementState();

    /** Returns number of registered thrusters. */
    int32 GetThrusterCount() const { return ThrusterStates.Num(); }

    /** Debug-only signature of current thruster slot ordering. */
    FString GetThrusterOrderSignature() const;

    /** Returns current interpolated actuator state in thruster-slot order. */
    void GetCurrentActuatorState(TArray<float>& OutThrottles, TArray<float>& OutGimbals) const;

    /** Returns desired actuator state in thruster-slot order. */
    void GetDesiredActuatorState(TArray<float>& OutThrottles, TArray<float>& OutGimbals) const;

    /** Mean absolute desired/current actuator magnitudes for lightweight telemetry. */
    float GetAverageAbsDesiredThrottle() const;
    float GetAverageAbsCurrentThrottle() const;
    float GetAverageAbsDesiredGimbal() const;
    float GetAverageAbsCurrentGimbal() const;

    /** Ensure array sizes are synchronized with thruster count. */
    void ResyncDesiredArrays();

    /** Enable or disable thruster force debug lines */
    void SetDrawDebugForces(bool bDraw) { bDrawDebugForces = bDraw; }

protected:
    /** Thruster state array, supports dynamic morphology. */
    UPROPERTY(Transient)
    TArray<FDroneThrusterState> ThrusterStates;

    /** Whether explicit per-thruster gimbal targets are active. */
    bool bExplicitGimbalTargets = false;

    /** Cached yaw command */
    float DesiredYaw;

    /** If true, draws debug lines for each thruster's force vector. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Debug")
    bool bDrawDebugForces = false;

    /**
     * Speed at which CurrentThrottle and CurrentGimbalTarget approach Desired values (used when bInstantThrusterActuatorResponse is false).
     * Higher = snappier motors. RL training often benefits from fast response or instant mode so the policy is not fighting actuator lag.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Physics")
    float ThrusterInterpSpeed = 40.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Physics")
    float GimbalInterpSpeed = 50.f;

    /**
     * When true, each tick sets current throttle/gimbal equal to desired (no FInterpTo lag).
     * Recommended for RL training so observations and physics match commanded actions; turn off for cinematic motor smoothing in gameplay.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Physics")
    bool bInstantThrusterActuatorResponse = true;

    /**
     * When true, clamps world angular velocity each tick (training crutch).
     * Prefer false for RL yaw curricula — a solver yaw cap fights proportional heading corrections.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Physics|Safety")
    bool bEnableAngularRateClamp = false;

    /** Maximum yaw rate in deg/s when bEnableAngularRateClamp is true. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Physics|Safety", meta=(ClampMin="30.0"))
    float MaxYawRateDegPerSec = 320.f;

    /** Maximum pitch/roll rates in deg/s when bEnableAngularRateClamp is true. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Physics|Safety", meta=(ClampMin="30.0"))
    float MaxPitchRollRateDegPerSec = 180.f;

    /** Apply forces for current throttles. Called during physics tick. */
    void ApplyThrusterForces();

    UPrimitiveComponent* RootPrim;
};