#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "DroneMovementComponent.h"
#include "DroneControlContract.h"
#include "Sound/SoundBase.h"
#include "DronePawn.generated.h"

USTRUCT()
struct MYPROJECT_API FDroneBehaviorLightNetState
{
	GENERATED_BODY()

	UPROPERTY()
	FLinearColor Color = FLinearColor::White;

	UPROPERTY()
	float VolumetricScattering = 2.f;
};

class AController;
class UDroneWeaponComponent;
class ULightComponent;
class UNiagaraComponent;
class UDroneTelemetrySamplerComponent;
class UDroneTelemetryDashboardWidget;

UCLASS()
class MYPROJECT_API ADronePawn : public APawn
{
    GENERATED_BODY()

public:
    ADronePawn();

    virtual void BeginPlay() override;
    virtual void Destroyed() override;
    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;
    virtual float TakeDamage(float DamageAmount, struct FDamageEvent const& DamageEvent,
        AController* EventInstigator, AActor* DamageCauser) override;

    /** Applies body damage and triggers full thruster failure when depleted. */
    void ModifyBodyHealth(float Delta);

    /** Movement component override */
    virtual UPawnMovementComponent* GetMovementComponent() const override;

    /** Expose movement component for blueprints */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Components")
    UStaticMeshComponent* MeshComp;
    
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Components")
    UDroneMovementComponent* MovementComp;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Components")
    UDroneWeaponComponent* WeaponComp;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Health")
    float BodyMaxHealth = 150.f;

    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Drone|Health")
    float BodyHealth = 150.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Physics")
    float BodyDamageImpulseStrength = 5000.f;

    /** Authoritative, mesh-independent physics & sensor envelope profile applied to MeshComp. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Physics")
    FDronePhysicsProfile PhysicsProfile;

    /** Returns the authoritative hull simulated physics body (MeshComp by default). */
    UFUNCTION(BlueprintPure, Category = "Drone|Physics")
    UPrimitiveComponent* GetPhysicsBody() const;

    /** Applies PhysicsProfile mass/COM/inertia/damping overrides and validates simple collision. */
    UFUNCTION(BlueprintCallable, Category = "Drone|Physics")
    void ApplyPhysicsProfileCalibration(const FDronePhysicsProfile& InProfile);

    /** Returns only the hull physics body's mass (kg), excluding constrained thruster assemblies. */
    UFUNCTION(BlueprintPure, Category = "Drone|Physics")
    float GetHullMassKg() const;

    /** Returns summed mass (kg) of all currently attached thruster assembly rigid bodies. */
    UFUNCTION(BlueprintPure, Category = "Drone|Physics")
    float GetConnectedAssembliesMassKg() const;

    /** Returns hull mass + currently attached thruster assembly masses (kg). */
    UFUNCTION(BlueprintPure, Category = "Drone|Physics")
    float GetTotalCoupledSystemMassKg() const;

    /** Authoritative navigation/sensor clearance envelope radius (cm), independent of visual mesh bounds. */
    UFUNCTION(BlueprintPure, Category = "Drone|Physics")
    float GetNavigationEnvelopeRadiusCm() const;

    /** Records timestamp of last policy inference update for BT/pilot diagnostics. */
    void MarkInferenceUpdated(double WorldTimeSec);
    double GetLastInferenceTimestampSec() const { return LastInferenceTimestampSec; }

    /** One-shot explosion Niagara (child of drone BP; leave Auto Activate off). Fired on all clients when body HP hits 0. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX")
    UNiagaraComponent* BodyExplosionNiagaraComponent = nullptr;

    UFUNCTION(BlueprintCallable, Category = "Drone|VFX")
    void SetBodyExplosionVfx(UNiagaraComponent* InNiagaraComp);

    /** Light modified by BTTask_SetLightColor (assign on the drone Blueprint or via SetLight). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Light")
    ULightComponent* BehaviorStateLight = nullptr;

    /** Server-authoritative (BT): replicated to clients + applied locally so everyone sees the same light. */
    UFUNCTION(BlueprintCallable, Category = "Drone|Light")
    void SetBehaviorLightAppearance(FLinearColor Color, float VolumetricScattering);

    /** Multicast so BT-driven cues play on every client (AI runs on server only). */
    UFUNCTION(NetMulticast, Reliable)
    void Multicast_PlaySoundAtLocation(USoundBase* Sound, FVector Location, float VolumeMultiplier = 1.f,
        float PitchMultiplier = 1.f);

    UFUNCTION(BlueprintCallable, Category = "Drone|Thruster")
    void SetLight(ULightComponent* InLight);


    /** REMOVE : Temporary test function to apply thrust from console command */
    UFUNCTION(Exec, BlueprintCallable, Category="Testing")
    void TestThrust(float Power);
   
    UFUNCTION(Exec, BlueprintCallable, Category="Testing")
    void TestYawRotation(float Direction); // Pass 1.0 for Right, -1.0 for Left

    UFUNCTION(Exec, BlueprintCallable, Category="Testing")
    void TestPitchRotation(float Direction); // Pass 1.0 for Forward Pitch, -1.0 for Backward Pitch

    UFUNCTION(Exec, BlueprintCallable, Category = "Testing")
    void TestDetachThruster(FString ThrusterSlot);
    
    UFUNCTION(Exec, BlueprintCallable, Category="Testing")
    void StopManualTest();

    /** Spawns/toggles the portfolio telemetry dashboard widget bound to this drone. */
    UFUNCTION(Exec, BlueprintCallable, Category = "Drone|Telemetry")
    void ToggleTelemetryDashboard();

    /** Starts or stops CSV/JSON telemetry recording for this drone under Saved/DroneTelemetry/. */
    UFUNCTION(Exec, BlueprintCallable, Category = "Drone|Telemetry")
    void ToggleTelemetryRecording();

public:
    // --- DECENTRALIZED BRAIN STATE ---
    
    /** BT Navigation Steer Target */
    void SetCommanderTargetLocation(const FVector& NewTarget);
    void ClearCommanderTarget();
    bool HasCommanderTarget() const { return bHasCommanderTarget; }
    FVector GetCommanderTargetLocation() const { return CommanderTargetLocation; }

    /** BT Strafing target (Dynamic Actor) */
    void SetCommanderLookAtActor(AActor* InActor);
    /** BT Strafing target (Static Vector) */
    void SetCommanderLookAtVector(const FVector& LookAtTarget);
    void ClearCommanderLookAtTarget();
    
    bool HasCommanderLookAt() const { return bHasCommanderLookAt; }
    bool GetCommanderLookAtTarget(FVector& OutLookAtTarget) const;

    /** Hard-resets ALL commander/pilot state. Call from TrainingManager on every episode reset
     *  to prevent stale world-space vectors leaking across PIE sessions or episode boundaries. */
    void ResetCommanderState();

    /**
     * Impose a soft speed cap (cm/s) that the DroneMovementComponent will use to brake
     * the drone when exceeded. Set per BT state (e.g. 400 = patrol, 1200 = combat).
     * Value of 0 means no override (fall back to DroneConfig::MaxAllowedSpeed).
     */
    void SetCommanderSpeedLimit(float MaxCmSec);
    void ClearCommanderSpeedLimit();
    float GetCommanderSpeedLimit() const { return bHasSpeedLimit ? CommanderSpeedLimit : 0.f; }
    UDroneWeaponComponent* GetWeaponComponent() const;

    UPROPERTY(Transient)
    class ADroneGameplayManager* RegisteredGameplayManager = nullptr;

private:
    UPROPERTY(ReplicatedUsing = OnRep_BehaviorLightNetState)
    FDroneBehaviorLightNetState BehaviorLightNetState;

    UFUNCTION()
    void OnRep_BehaviorLightNetState();

    void ApplyBehaviorLightAppearance();

    UFUNCTION(NetMulticast, Reliable)
    void Multicast_PlayBodyExplosionFx();

    void PlayBodyExplosionFxLocal();

    UPROPERTY(Transient)
    uint8 bHasCommanderTarget : 1;

    UPROPERTY(Transient)
    FVector CommanderTargetLocation;

    UPROPERTY(Transient)
    uint8 bHasCommanderLookAt : 1;

    UPROPERTY(Transient)
    FVector CommanderLookAtVector;
    
    UPROPERTY(Transient)
    AActor* CommanderLookAtActor = nullptr;

    /** Soft speed cap set by BT tasks; 0 = no override. */
    float CommanderSpeedLimit = 0.f;
    bool bHasSpeedLimit = false;

    double LastInferenceTimestampSec = -1.0;

    UPROPERTY(Transient)
    UDroneTelemetryDashboardWidget* ActiveDashboardWidget = nullptr;
};