#include "ThrusterComponent.h"
#include "DroneMovementComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Net/UnrealNetwork.h"
#include "NiagaraComponent.h"

UThrusterComponent::UThrusterComponent()
{
    PrimaryComponentTick.bCanEverTick = true;
    bEditableWhenInherited = true;
    SetIsReplicatedByDefault(true);

    MaxThrust = 1000.f;
    MaxHealth = 50.f;
    Health = MaxHealth;
    CurrentHealth = 1.f;
    DamageImpulseStrength = 5000.f;
}

void UThrusterComponent::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);
    DOREPLIFETIME(UThrusterComponent, bIsDetached);
    DOREPLIFETIME(UThrusterComponent, ReplicatedGimbalTarget);
    DOREPLIFETIME(UThrusterComponent, ReplicatedSmokeActive);
}

// ---------------------------------------------------------------------------
// BeginPlay
// This is the ONLY place we force-rebuild the mesh transform cache.
// BeginPlay is guaranteed to run after ALL SCS components are attached to
// their parents, so GetAttachParent() on LinkedMesh is always valid here.
// Do NOT rely on the cache being built earlier (Construction Script or
// OnRegister) — the SCS attachment hierarchy is not finalized that early.
// ---------------------------------------------------------------------------
void UThrusterComponent::BeginPlay()
{
    Super::BeginPlay();

    CachedParentMesh = Cast<UPrimitiveComponent>(GetAttachParent());

    Health = FMath::Clamp(Health, 0.f, FMath::Max(MaxHealth, KINDA_SMALL_NUMBER));
    RefreshNormalizedHealth();

    // Force re-arm so we always get a fresh cache with a valid OriginalLinkedMeshParent.
    // Construction Script may have set LinkedMesh earlier but its GetAttachParent()
    // was null at that point — BeginPlay fixes it.
    bInitialMeshRotCached = false;
    CacheLinkedMeshTransform();

    AActor* Owner = GetOwner();
    if (Owner)
    {
        UDroneMovementComponent* Movement = Owner->FindComponentByClass<UDroneMovementComponent>();
        if (Movement)
        {
            Movement->RegisterThruster(this);
        }
    }
}

// ---------------------------------------------------------------------------
// CacheLinkedMeshTransform
// Captures the linked mesh's authored zero-gimbal relative transform.
// No-op if LinkedMesh is null or cache is already valid.
// Call only after bInitialMeshRotCached has been reset to false.
// ---------------------------------------------------------------------------
void UThrusterComponent::CacheLinkedMeshTransform()
{
    if (!LinkedMesh || bInitialMeshRotCached) return;

    InitialLinkedMeshRelativeQuat      = LinkedMesh->GetRelativeTransform().GetRotation();
    InitialLinkedMeshRelativeTransform = LinkedMesh->GetRelativeTransform();
    OriginalLinkedMeshParent           = LinkedMesh->GetAttachParent();
    bInitialMeshRotCached = true;
}

// ---------------------------------------------------------------------------
// SetLinkedMesh
// Blueprint-callable — the Construction Script calls this to wire each
// ThrusterComponent to its propeller mesh.
//
// Workflow (same as CollisionProxy):
//   1. Open Construction Script.
//   2. Drag ThrusterComponent_FL from Components panel onto the graph.
//   3. Drag PropellerMesh_FL from Components panel onto the graph.
//   4. From ThrusterComponent_FL, pull a wire → "Set Linked Mesh".
//   5. Connect PropellerMesh_FL to the In Mesh pin.
//   Repeat for each thruster.
//
// Note: the cache is re-armed here but will be overwritten again at
// BeginPlay (where GetAttachParent is guaranteed valid). That is correct.
// ---------------------------------------------------------------------------
void UThrusterComponent::SetLinkedMesh(UStaticMeshComponent* InMesh)
{
    if (LinkedMesh == InMesh) return;

    LinkedMesh = InMesh;

    // Attempt an early cache (may capture a null parent before BeginPlay).
    // BeginPlay will always force a clean rebuild, so this is just a best-effort.
    bInitialMeshRotCached = false;
    CacheLinkedMeshTransform();
}

void UThrusterComponent::SetThrusterSmokeVfx(UNiagaraComponent* InNiagaraComp)
{
    SmokeNiagaraComponent = InNiagaraComp;
    if (GetOwner() && GetOwner()->HasAuthority())
    {
        UpdateSmokeVfxFromHealth();
    }
    else
    {
        ApplySmokeVfxActive(ReplicatedSmokeActive);
    }
}

void UThrusterComponent::SetThrusterVfx(UNiagaraComponent* InNiagaraComp)
{
    SetThrusterSmokeVfx(InNiagaraComp);
}

// ---------------------------------------------------------------------------
// TickComponent — drives gimbal rotation on the linked propeller mesh.
// ---------------------------------------------------------------------------
void UThrusterComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
    Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

    float DesiredAngle = TargetGimbalAlpha * MaxGimbalAngle;
    CurrentGimbalAngle = FMath::FInterpTo(CurrentGimbalAngle, DesiredAngle, DeltaTime, GimbalInterpSpeed / MaxGimbalAngle);

    // Rotate LinkedMesh to match current gimbal angle.
    // LinkedMesh and this ThrusterComponent are SIBLINGS under the same parent,
    // so SetRelativeRotation operates in parent-local space.
    if (LinkedMesh && !bIsDetached && bInitialMeshRotCached)
    {
        const FQuat ComponentRelativeQuat = GetRelativeTransform().GetRotation();
        const FVector GimbalAxisInParent  = ComponentRelativeQuat.RotateVector(GimbalAxis.GetSafeNormal());
        const FQuat   GimbalDelta(GimbalAxisInParent, FMath::DegreesToRadians(CurrentGimbalAngle));
        LinkedMesh->SetRelativeRotation(GimbalDelta * InitialLinkedMeshRelativeQuat);
    }
}

FVector UThrusterComponent::GetCurrentThrustVector() const
{
    FVector Up = GetUpVector();
    FVector WorldAxis = GetComponentTransform().TransformVectorNoScale(GimbalAxis).GetSafeNormal();

    // If axis is parallel to Up, rotating Up around it yields no tilt.
    // Provide a safe, perpendicular fallback so thrust-vector debugging reflects actual intended gimbal tilt.
    if (WorldAxis.IsNearlyZero() || FMath::Abs(FVector::DotProduct(WorldAxis, Up)) > 0.95f)
    {
        const FVector Fallback = FVector::CrossProduct(Up, GetForwardVector()).GetSafeNormal();
        WorldAxis = Fallback.IsNearlyZero() ? GetRightVector() : Fallback;
    }

    return Up.RotateAngleAxis(CurrentGimbalAngle, WorldAxis);
}

void UThrusterComponent::SetGimbalTarget(float TargetAlpha)
{
    TargetGimbalAlpha = FMath::Clamp(TargetAlpha, -1.f, 1.f);

    if (GetOwnerRole() == ROLE_Authority)
    {
        ReplicatedGimbalTarget = static_cast<uint8>(FMath::Clamp(FMath::RoundToInt((TargetGimbalAlpha + 1.f) * 127.5f), 0, 255));
    }
}

float UThrusterComponent::GetAppliedThrust(float Throttle) const
{
    if (!IsOperational()) return 0.f;
    return FMath::Clamp(Throttle, -1.f, 1.f) * MaxThrust;
}

void UThrusterComponent::ApplyNormalizedDamage(float NormalizedAmount, FVector ImpulseDir, float RawDamage, FVector HitLocation)
{
    if (bIsDetached) return;

    if (CachedParentMesh)
    {
        CachedParentMesh->AddImpulseAtLocation(ImpulseDir * DamageImpulseStrength, HitLocation);
    }

    if (GetOwnerRole() == ROLE_Authority)
    {
        const float DamageToApply = (RawDamage > 0.f) ? RawDamage : (FMath::Max(0.f, NormalizedAmount) * MaxHealth);
        TakeThrusterDamage(DamageToApply);
    }
}

void UThrusterComponent::TakeThrusterDamage(float Damage)
{
    if (bIsDetached || Damage <= 0.f) return;

    const float PreHealth = Health;
    Health = FMath::Clamp(Health - Damage, 0.f, FMath::Max(MaxHealth, KINDA_SMALL_NUMBER));

    if (Health <= 0.f)
    {
        DetachAndFallFromPreHealth(PreHealth);
        return;
    }

    RefreshNormalizedHealth();
}

void UThrusterComponent::DetachAndFall()
{
    DetachAndFallFromPreHealth(Health);
}

void UThrusterComponent::FailThruster()
{
    if (GetOwnerRole() < ROLE_Authority || bIsDetached) return;

    bIsDetached = true;
    Health = 0.f;
    RefreshNormalizedHealth();
}

void UThrusterComponent::DetachAndFallFromPreHealth(float PreDetachHealthForSmokeLatch)
{
    if (GetOwnerRole() < ROLE_Authority || bIsDetached) return;

    const float HalfHp = MaxHealth * 0.5f;
    const bool bKeepSmokeOnDebris =
        ReplicatedSmokeActive
        || (PreDetachHealthForSmokeLatch > KINDA_SMALL_NUMBER
            && PreDetachHealthForSmokeLatch <= HalfHp + KINDA_SMALL_NUMBER);

    bIsDetached = true;
    Health = 0.f;
    ReplicatedSmokeActive = bKeepSmokeOnDebris;

    RefreshNormalizedHealth();
    OnRep_bIsDetached();
}

// ---------------------------------------------------------------------------
// OnRep_bIsDetached
// Visually separates the thruster arm mesh and gives it physics.
// GUARD: must only run when bIsDetached is actually true.
// Without the guard, any spurious replication callback (e.g. listen-server
// PIE initial-state sync) would detach the mesh on a fully healthy thruster.
// ---------------------------------------------------------------------------
void UThrusterComponent::OnRep_bIsDetached()
{
    // Safety guard — do nothing if the thruster is actually healthy.
    // This prevents spurious replication callbacks from detaching the mesh.
    if (!bIsDetached) return;

    if (CollisionProxy)
    {
        CollisionProxy->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        CollisionProxy->SetVisibility(false);
    }

    if (!LinkedMesh)
    {
        ApplySmokeVfxActive(ReplicatedSmokeActive);
        return;
    }

    const FVector ParentVelocity = GetOwner() ? GetOwner()->GetVelocity() : FVector::ZeroVector;

    //TODO : either create fake copy debris or see if detaching small mass is fine
    LinkedMesh->DetachFromComponent(FDetachmentTransformRules::KeepWorldTransform);
    //LinkedMesh->SetVisibility(false);

    LinkedMesh->SetSimulatePhysics(true);
    LinkedMesh->SetCollisionProfileName(TEXT("PhysicsActor"));
    LinkedMesh->SetPhysicsLinearVelocity(ParentVelocity);
    LinkedMesh->AddAngularImpulseInDegrees(
        FVector(FMath::RandRange(-20, 20), FMath::RandRange(-20, 20), 10.f),
        NAME_None,
        true);

    ApplySmokeVfxActive(ReplicatedSmokeActive);
}

void UThrusterComponent::OnRep_ReplicatedGimbalTarget()
{
    TargetGimbalAlpha = (static_cast<float>(ReplicatedGimbalTarget) / 127.5f) - 1.f;
}

void UThrusterComponent::OnRep_ReplicatedSmokeActive()
{
    ApplySmokeVfxActive(ReplicatedSmokeActive);
}

// ---------------------------------------------------------------------------
// ResetForTraining
// Called at the start of every training episode.
// Must unconditionally restore the linked mesh to its attached, visible state.
// Uses a fallback parent chain so re-attachment succeeds even when
// OriginalLinkedMeshParent was not cached (e.g. first spawn before BeginPlay).
// ---------------------------------------------------------------------------
void UThrusterComponent::ResetForTraining()
{
    // --- Clear detach state before health/smoke so smoke logic sees an attached thruster. ---
    bIsDetached = false;

    // --- Restore health ---
    Health = MaxHealth;
    RefreshNormalizedHealth();

    // --- Unconditionally restore LinkedMesh ---
    // We do NOT gate this on bWasDetached. If the mesh is detached, physics-simulating,
    // or hidden for ANY reason, this block corrects it. This makes the reset robust
    // against the following failure modes:
    //   • Spurious OnRep_bIsDetached call detached the mesh before the guard was added.
    //   • OriginalLinkedMeshParent was null on first spawn (Construction Script timing).
    //   • Any other editor/PIE edge case that touched mesh state unexpectedly.
    if (LinkedMesh)
    {
        // Stop physics and reset collision so the mesh is a passive visual again.
        LinkedMesh->SetSimulatePhysics(false);
        LinkedMesh->SetCollisionProfileName(TEXT("NoCollision"));
        LinkedMesh->SetHiddenInGame(false);
        LinkedMesh->SetVisibility(true);

        // Re-attach if the mesh is currently detached from the hierarchy.
        // Prefer the cached original parent; fall back to the owner's root component
        // if OriginalLinkedMeshParent is null (first spawn before BeginPlay caches it).
        if (!LinkedMesh->GetAttachParent())
        {
            USceneComponent* ReattachTarget = OriginalLinkedMeshParent;
            if (!ReattachTarget && GetOwner())
            {
                ReattachTarget = GetOwner()->GetRootComponent();
            }

            if (ReattachTarget)
            {
                LinkedMesh->AttachToComponent(
                    ReattachTarget,
                    FAttachmentTransformRules::SnapToTargetNotIncludingScale);
            }
        }

        // Restore the authored relative transform if the cache is valid.
        if (bInitialMeshRotCached)
        {
            LinkedMesh->SetRelativeTransform(InitialLinkedMeshRelativeTransform);
        }
    }

    // --- Restore collision proxy ---
    if (CollisionProxy && CollisionProxy != LinkedMesh)
    {
        CollisionProxy->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
        CollisionProxy->SetVisibility(false); // always hidden in game
    }

    // --- Re-enable tick & visibility ---
    // Dynamically spawned drones may have the root thruster component hidden,
    // which culls all attached meshes even if LinkedMesh->SetVisibility(true) is called.
    SetVisibility(true, false);
    SetActive(true);
    SetComponentTickEnabled(true);
}

void UThrusterComponent::RefreshNormalizedHealth()
{
    const float SafeMaxHealth = FMath::Max(MaxHealth, KINDA_SMALL_NUMBER);
    CurrentHealth = FMath::Clamp(Health / SafeMaxHealth, 0.f, 1.f);
    if (GetOwner() && GetOwner()->HasAuthority())
    {
        UpdateSmokeVfxFromHealth();
    }
}

void UThrusterComponent::UpdateSmokeVfxFromHealth()
{
    if (GetOwnerRole() != ROLE_Authority)
    {
        return;
    }

    const float HalfHp = MaxHealth * 0.5f;
    bool bWantSmoke = false;

    if (!bIsDetached)
    {
        bWantSmoke = Health > KINDA_SMALL_NUMBER && Health <= HalfHp + KINDA_SMALL_NUMBER;
    }
    else
    {
        // Debris: keep smoke if it was latched at detach (follows LinkedMesh children).
        bWantSmoke = ReplicatedSmokeActive;
    }

    ReplicatedSmokeActive = bWantSmoke;
    ApplySmokeVfxActive(bWantSmoke);
}

void UThrusterComponent::ApplySmokeVfxActive(bool bEnable)
{
    if (!SmokeNiagaraComponent)
    {
        return;
    }

    if (!bEnable)
    {
        SmokeNiagaraComponent->DeactivateImmediate();
        SmokeNiagaraComponent->SetActive(false, true);
        return;
    }

    SmokeNiagaraComponent->SetActive(true, true);
}