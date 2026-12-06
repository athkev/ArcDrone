#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "ThrusterComponent.generated.h"

class UPrimitiveComponent;
class UStaticMeshComponent;
class UNiagaraComponent;

UCLASS(ClassGroup=(Custom), BlueprintType, Blueprintable, ShowCategories=(Transform, Mobility), meta=(BlueprintSpawnableComponent))
class MYPROJECT_API UThrusterComponent : public USceneComponent
{
    GENERATED_BODY()

public:
    UThrusterComponent();

    virtual void BeginPlay() override;
    virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;

    /** Mesh that visually represents this thruster and is detached on failure.
     *  Set Collision Presets to NoCollision — this mesh is purely visual.
     *  Gimbal rotation is applied to this mesh every tick.
     *
     *  HOW TO ASSIGN (same workflow as Collision Proxy):
     *  1. Open the Blueprint's Construction Script.
     *  2. Drag the ThrusterComponent from the Components panel onto the graph.
     *  3. Drag the PropellerMesh component from the Components panel onto the graph.
     *  4. From the ThrusterComponent node, drag out a wire and search
     *     "Set Linked Mesh" — connect the PropellerMesh reference to its input pin. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Thruster")
    UStaticMeshComponent* LinkedMesh = nullptr;

    /** Explicit callable — same underlying operation as the auto-generated
     *  "Set Linked Mesh" property setter, but also re-arms the gimbal cache.
     *  Both nodes work identically from the Construction Script. */
    UFUNCTION(BlueprintCallable, Category = "Drone|Thruster")
    void SetLinkedMesh(UStaticMeshComponent* InMesh);

    /** Assign looping smoke Niagara component from Construction Script (Auto Activate off in editor). */
    UFUNCTION(BlueprintCallable, Category = "Drone|Thruster")
    void SetThrusterSmokeVfx(UNiagaraComponent* InNiagaraComp);

    /** Alias for Set Thruster Smoke Vfx (older Blueprint graphs). */
    UFUNCTION(BlueprintCallable, Category = "Drone|Thruster")
    void SetThrusterVfx(UNiagaraComponent* InNiagaraComp);

    /** Optional invisible collision-only primitive (e.g. a hidden sphere) placed at the
     *  thruster's physical location for projectile hit-detection.
     *  Assign in the Blueprint — set Hidden In Game = true, Collision Preset = PhysicsBody block.
     *  This component does NOT rotate and has no physics simulation. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Thruster")
    UPrimitiveComponent* CollisionProxy = nullptr;

    /**
     * Returns the current direction of thrust in world space.
     * This accounts for the gimbal rotation.
     */
    UFUNCTION(BlueprintPure, Category = "Drone|Thruster")
    FVector GetCurrentThrustVector() const;

    /** Set the target gimbal percentage [-1, 1]. */
    void SetGimbalTarget(float TargetAlpha);

    /** Maximum force this thruster can apply (Newtons) */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Thruster")
    float MaxThrust = 1000.0f;

    /** Raw health pool used for damage and detachment. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Thruster")
    float MaxHealth = 50.0f;

    /** Current raw health points. */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="Thruster")
    float Health = 50.0f;

    /** Current operational health [0,1] */
    UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="Thruster")
    float CurrentHealth = 1.0f;

    /** Impulse applied when this thruster is hit. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Thruster")
    float DamageImpulseStrength = 5000.0f;

    /** Axis around which the thruster rotates in Component Space. Default is Forward (Roll). */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal")
    FVector GimbalAxis = FVector(1.f, 0.f, 0.f);

    /** Max rotation in degrees. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal")
    float MaxGimbalAngle = 15.0f;

    /** Speed of the gimbal servo in degrees per second. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal")
    float GimbalInterpSpeed = 300.0f;

    /** Looping smoke Niagara: parent under LinkedMesh so it stays on the debris when detached. Auto Activate off. On when attached and Health <= half MaxHealth; keeps playing on debris if it was on at detach. */
    UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX")
    UNiagaraComponent* SmokeNiagaraComponent = nullptr;

    /** Apply a throttle input [-1,1] to compute thrust for this frame */
    float GetAppliedThrust(float Throttle) const;

    /**
     * Fully restores this thruster to factory-new state for the next training episode.
     * Resets health, clears bIsDetached, re-attaches and disables physics on LinkedMesh,
     * restores CollisionProxy, and re-enables the component tick.
     * Safe to call even if the thruster was never damaged.
     */
    void ResetForTraining();

    /** True if the thruster arm has physically separated from the drone body (DetachAndFall).
     *  Only detached thrusters produce zero thrust — health damage alone does NOT cut output. */
    UFUNCTION(BlueprintPure, Category = "Drone|Thruster")
    bool IsDetached() const { return bIsDetached; }

    /** True while the thruster can still generate force. */
    UFUNCTION(BlueprintPure, Category = "Drone|Thruster")
    bool IsOperational() const { return !bIsDetached && CurrentHealth > 0.f; }

    /** Returns true if the provided hit component belongs to this thruster.
     *  Checks both the visual LinkedMesh and the optional invisible CollisionProxy. */
    bool OwnsHitComponent(UPrimitiveComponent* HitComp) const
    {
        return (LinkedMesh   && LinkedMesh   == HitComp)
            || (CollisionProxy && CollisionProxy == HitComp);
    }

    /** Apply hit impulse and convert incoming damage into thruster health loss. */
    void ApplyNormalizedDamage(float NormalizedAmount, FVector ImpulseDir, float RawDamage, FVector HitLocation);

    /** Directly apply raw damage to this thruster. */
    void TakeThrusterDamage(float Damage);


    /** Fail the thruster with 0 throttle. */
    void FailThruster();

    /** Detach the linked mesh and let it fall with physics. */
    void DetachAndFall();

private:
    void DetachAndFallFromPreHealth(float PreDetachHealthForSmokeLatch);

    void RefreshNormalizedHealth();

    float CurrentGimbalAngle = 0.0f;
    float TargetGimbalAlpha = 0.0f;

    /** Captures the LinkedMesh initial relative transform for gimbal composition.
     *  No-op if LinkedMesh is null or the cache is already valid. */
    void CacheLinkedMeshTransform();

    /** Cached initial relative rotation of LinkedMesh (its authored "zero gimbal" pose).
     *  Stored at BeginPlay so the gimbal delta is composed on top of it every tick.
     *  Required because LinkedMesh is a sibling of this component (both under DroneBody),
     *  not a child, so we must preserve its authored offset rotation. */
    FQuat InitialLinkedMeshRelativeQuat = FQuat::Identity;
    bool  bInitialMeshRotCached = false;

    /** Full authored relative transform of LinkedMesh, cached at BeginPlay.
     *  Used by ResetForTraining() to re-attach the mesh to its original parent
     *  after DetachAndFall() has sent it flying as debris. */
    FTransform InitialLinkedMeshRelativeTransform = FTransform::Identity;

    /** Original attach parent of LinkedMesh, cached at BeginPlay.
     *  Required to re-attach the mesh to the correct component after DetachAndFall(). */
    UPROPERTY()
    USceneComponent* OriginalLinkedMeshParent = nullptr;

    UPROPERTY()
    UPrimitiveComponent* CachedParentMesh = nullptr;


protected:
    UPROPERTY(ReplicatedUsing = OnRep_bIsDetached)
    bool bIsDetached = false;

    UFUNCTION()
    void OnRep_bIsDetached();

    UPROPERTY(ReplicatedUsing = OnRep_ReplicatedGimbalTarget)
    uint8 ReplicatedGimbalTarget = 127;

    UPROPERTY(ReplicatedUsing = OnRep_ReplicatedSmokeActive)
    bool ReplicatedSmokeActive = false;

    UFUNCTION()
    void OnRep_ReplicatedGimbalTarget();

    UFUNCTION()
    void OnRep_ReplicatedSmokeActive();

    virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;

private:
    void UpdateSmokeVfxFromHealth();
    void ApplySmokeVfxActive(bool bEnable);
};