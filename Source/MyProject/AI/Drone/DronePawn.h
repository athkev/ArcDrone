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
class UNiagaraSystem;
class ADronePawn;

DECLARE_DYNAMIC_MULTICAST_DELEGATE_TwoParams(FOnDroneDied, ADronePawn*, DeadDrone, FName, Reason);
class UDroneTelemetrySamplerComponent;
class UDroneTelemetryDashboardWidget;
class UDroneReelHUDWidget;

UCLASS()
class MYPROJECT_API ADronePawn : public APawn
{
    GENERATED_BODY()

public:
    ADronePawn();

    virtual void BeginPlay() override;
    virtual void Tick(float DeltaSeconds) override;
    virtual void Destroyed() override;
    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;
    virtual float TakeDamage(float DamageAmount, struct FDamageEvent const& DamageEvent,
        AController* EventInstigator, AActor* DamageCauser) override;

    /** Applies body damage and triggers full thruster failure when depleted. */
    void ModifyBodyHealth(float Delta);

    /** Restores BodyHealth to BodyMaxHealth (training episode reset / respawn). Does not touch thrusters. */
    UFUNCTION(BlueprintCallable, Category = "Drone|Health")
    void ResetBodyHealth();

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

    /** Applies the DroneConfig thruster damage model to every thruster (training and gameplay managers call this). */
    UFUNCTION(BlueprintCallable, Category = "Drone|Damage")
    void ApplyThrusterDamageModel(bool bScaleMaxThrustWithHealth, float MinDegradedThrustFraction);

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

    /**
     * Explosion Niagara system spawned at the drone's location on death (fire-and-forget, survives the actor).
     * Preferred over BodyExplosionNiagaraComponent, which is used only when this is empty.
     */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX")
    UNiagaraSystem* ExplosionVfxSystem = nullptr;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX")
    FVector ExplosionVfxScale = FVector::OneVector;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX")
    USoundBase* ExplosionSound = nullptr;

    // ---------------------------------------------------------------
    // Death
    // ---------------------------------------------------------------

    /**
     * Kills the drone (authority): explosion VFX/sound, all thrusters blown off, AI + policy control stopped, hull
     * hidden (optional), actor destroyed after DeathDestroyDelaySec. When death is disabled (training), the event
     * is only recorded for the training manager (ConsumeLethalEvent) and nothing is destroyed.
     */
    UFUNCTION(BlueprintCallable, Category = "Drone|Death")
    void Die(FName Reason);

    UFUNCTION(BlueprintPure, Category = "Drone|Death")
    bool IsDead() const { return bIsDead; }

    /** Training managers disable death so episodes are reset instead of destroying the pawn. */
    void SetDeathEnabled(bool bEnabled) { bDeathEnabled = bEnabled; }

    /** Training: returns true once per lethal event recorded while death was disabled. */
    bool ConsumeLethalEvent(FName& OutReason);

    UPROPERTY(BlueprintAssignable, Category = "Drone|Death")
    FOnDroneDied OnDroneDied;

    /** When false, lethal events are only recorded (training). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Death")
    bool bDeathEnabled = true;

    /** Seconds after death before the actor is destroyed. 0 = keep the wreck. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Death", meta = (ClampMin = "0"))
    float DeathDestroyDelaySec = 6.f;

    /** Hide the hull (and other non-VFX visuals) and disable its collision on death; false leaves a falling wreck. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Death")
    bool bHideHullOnDeath = true;

    /** Radial velocity change (cm/s) pushing the blown-off thrusters (and a visible wreck) away from the blast. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Death", meta = (ClampMin = "0"))
    float ExplosionDebrisVelocityCmSec = 700.f;

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Death", meta = (ClampMin = "10"))
    float ExplosionDebrisRadiusCm = 400.f;

    // ---------------------------------------------------------------
    // Fragility (after losing thrusters)
    // ---------------------------------------------------------------

    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Damage|Fragility")
    bool bApplyFragilityRules = true;

    /** Number of lost thrusters at which the fragility rules below start applying. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Damage|Fragility", meta = (ClampMin = "1", ClampMax = "4"))
    int32 MinLostThrustersForFragility = 1;

    /** Closing speed (cm/s) along the contact normal that kills a fragile drone (floor, walls, other drones). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Damage|Fragility", meta = (ClampMin = "0"))
    float LethalImpactSpeedCmSec = 600.f;

    /** Extra distance (cm) below the hull envelope's half-height that still counts as "on the ground". */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Damage|Fragility", meta = (ClampMin = "0"))
    float GroundCheckMarginCm = 30.f;

    /** Tilt from upright (deg) at or above which a grounded drone counts as flipped over. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Damage|Fragility", meta = (ClampMin = "0", ClampMax = "180"))
    float GroundFlippedTiltDeg = 90.f;

    /** Below this speed (cm/s) a grounded drone counts as stuck. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Damage|Fragility", meta = (ClampMin = "0"))
    float GroundStuckSpeedCmSec = 60.f;

    /** Seconds flipped / stuck on the ground before damage starts. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Damage|Fragility", meta = (ClampMin = "0"))
    float GroundDamageGraceSec = 1.5f;

    /** Body damage per second while flipped / stuck on the ground after the grace period. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Damage|Fragility", meta = (ClampMin = "0"))
    float GroundDamagePerSec = 25.f;

    UFUNCTION(BlueprintPure, Category = "Drone|Damage|Fragility")
    int32 GetLostThrusterCount() const;

    /** True when enough thrusters are lost for the fragility rules to apply. */
    UFUNCTION(BlueprintPure, Category = "Drone|Damage|Fragility")
    bool IsFragile() const;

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

    /** Spawns/toggles the portfolio reel HUD (thruster rings, horizon, stats, graphs, event toasts) bound to this drone. */
    UFUNCTION(Exec, BlueprintCallable, Category = "Drone|Telemetry")
    void ToggleReelHUD();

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

    UFUNCTION()
    void OnHullHit(UPrimitiveComponent* HitComponent, AActor* OtherActor, UPrimitiveComponent* OtherComp,
        FVector NormalImpulse, const FHitResult& Hit);

    UFUNCTION()
    void OnRep_IsDead();

    /** Hides the hull / disables its collision (runs on server and clients). */
    void ApplyDeathPresentationLocal();

    void TickGroundHazard(float DeltaSeconds);
    bool IsTouchingGround() const;

    UPROPERTY(ReplicatedUsing = OnRep_IsDead)
    bool bIsDead = false;

    FName DeathReason = NAME_None;
    /** Lethal impact recorded in a physics hit callback; processed on the next Tick (no physics edits mid-callback). */
    FName PendingImpactDeathReason = NAME_None;
    bool bLethalEventPending = false;
    FName PendingLethalReason = NAME_None;

    /** Hull velocity at the start of the frame (pre-collision) for impact-speed checks. */
    FVector PreStepLinearVelocity = FVector::ZeroVector;
    float GroundHazardTimeSec = 0.f;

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

    UPROPERTY(Transient)
    UDroneReelHUDWidget* ActiveReelHUDWidget = nullptr;
};