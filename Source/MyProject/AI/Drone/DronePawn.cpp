#include "DronePawn.h"
#include "ThrusterComponent.h"
#include "DroneThrusterAssembly.h"
#include "Components/LightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "PhysicsEngine/BodySetup.h"
#include "Engine/StaticMesh.h"
#include "Engine/DamageEvents.h"
#include "Kismet/GameplayStatics.h"
#include "MyProject/AI/Learning/DroneGameplayManager.h"
#include "MyProject/AI/Drone/DroneAIController.h"
#include "MyProject/AI/Drone/DroneWeaponComponent.h"
#include "MyProject/AI/Telemetry/DroneTelemetrySamplerComponent.h"
#include "MyProject/AI/Telemetry/DroneTelemetryWidgets.h"
#include "MyProject/AI/Telemetry/DroneReelHUD.h"
#include "Net/UnrealNetwork.h"
#include "NiagaraComponent.h"
#include "NiagaraFunctionLibrary.h"
#include "NiagaraSystem.h"
#include "AIController.h"
#include "BrainComponent.h"
#include "Components/BoxComponent.h"
#include "Components/LightComponent.h"
#include "MyProject/AI/Drone/DroneProjectile.h"
#include "Sound/SoundBase.h"

ADronePawn::ADronePawn()
{
    // Keep actor tick enabled so attached components (weapon) reliably tick in all runtime modes.
    PrimaryActorTick.bCanEverTick = true;
    PrimaryActorTick.bStartWithTickEnabled = true;

    // Explicitly zero bitfield members - they are NOT default-initialized like bool.
    bHasCommanderTarget = 0;
    bHasCommanderLookAt = 0;

    // set root component
    MeshComp = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Mesh"));
    RootComponent = MeshComp;

    MovementComp = CreateDefaultSubobject<UDroneMovementComponent>(TEXT("DroneMovement"));
    MovementComp->UpdatedComponent = MeshComp;
    
    WeaponComp = CreateDefaultSubobject<UDroneWeaponComponent>(TEXT("DroneWeapon"));
    WeaponComp->SetupAttachment(MeshComp);

    BodyMaxHealth = 150.f;
    BodyHealth = BodyMaxHealth;
    BodyDamageImpulseStrength = 5000.f;
    bReplicates = true;

}

void ADronePawn::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
    Super::GetLifetimeReplicatedProps(OutLifetimeProps);
    DOREPLIFETIME(ADronePawn, BehaviorLightNetState);
    DOREPLIFETIME(ADronePawn, bIsDead);
}

void ADronePawn::BeginPlay()
{
    ApplyPhysicsProfileCalibration(PhysicsProfile);

    Super::BeginPlay();
    ApplyBehaviorLightAppearance();

    if (HasAuthority())
    {
        // Defensive reset to avoid stale non-idle weapon phase across PIE/listen-server sessions.
        if (UDroneWeaponComponent* RuntimeWeaponComp = GetWeaponComponent())
        {
            RuntimeWeaponComp->ForceResetState();
        }

        // Hull hit events drive the high-speed-impact rule for fragile (thruster-lost) drones.
        if (UPrimitiveComponent* PhysBody = GetPhysicsBody())
        {
            PhysBody->SetNotifyRigidBodyCollision(true);
            PhysBody->OnComponentHit.AddUniqueDynamic(this, &ADronePawn::OnHullHit);
        }
    }

    // Auto-Register to the gameplay live inference manager if it exists in the world
    if (ADroneGameplayManager* GManager = Cast<ADroneGameplayManager>(UGameplayStatics::GetActorOfClass(GetWorld(), ADroneGameplayManager::StaticClass())))
    {
        GManager->RegisterDrone(this);
    }
}

void ADronePawn::SetLight(ULightComponent* InLight)
{
    BehaviorStateLight = InLight;
    ApplyBehaviorLightAppearance();
}

void ADronePawn::SetBehaviorLightAppearance(FLinearColor Color, float VolumetricScattering)
{
    if (!HasAuthority())
    {
        return;
    }

    BehaviorLightNetState.Color = Color;
    BehaviorLightNetState.VolumetricScattering = VolumetricScattering;
    ApplyBehaviorLightAppearance();
}

void ADronePawn::OnRep_BehaviorLightNetState()
{
    ApplyBehaviorLightAppearance();
}

void ADronePawn::ApplyBehaviorLightAppearance()
{
    if (!BehaviorStateLight)
    {
        return;
    }

    BehaviorStateLight->SetLightColor(BehaviorLightNetState.Color);
    BehaviorStateLight->SetVolumetricScatteringIntensity(BehaviorLightNetState.VolumetricScattering);
}

void ADronePawn::Multicast_PlaySoundAtLocation_Implementation(USoundBase* Sound, FVector Location,
    float VolumeMultiplier, float PitchMultiplier)
{
    if (!Sound || !GetWorld())
    {
        return;
    }

    UGameplayStatics::PlaySoundAtLocation(this, Sound, Location, VolumeMultiplier, PitchMultiplier);
}

void ADronePawn::Destroyed()
{
    // Cleanly unregister before memory is wiped
    if (RegisteredGameplayManager)
    {
        RegisteredGameplayManager->UnregisterDrone(this);
    }

    // Clean up any spawned thruster assembly actors owned by this drone.
    TArray<UThrusterComponent*> Thrusters;
    GetComponents<UThrusterComponent>(Thrusters);
    for (UThrusterComponent* Thruster : Thrusters)
    {
        if (Thruster && Thruster->ThrusterAssemblyActor && IsValid(Thruster->ThrusterAssemblyActor))
        {
            Thruster->ThrusterAssemblyActor->Destroy();
            Thruster->ThrusterAssemblyActor = nullptr;
        }
    }
    
    Super::Destroyed();
}

UPrimitiveComponent* ADronePawn::GetPhysicsBody() const
{
    return MeshComp;
}

void ADronePawn::ApplyPhysicsProfileCalibration(const FDronePhysicsProfile& InProfile)
{
    PhysicsProfile = InProfile;

    if (MeshComp)
    {
        if (UStaticMesh* HullMesh = MeshComp->GetStaticMesh())
        {
            if (UBodySetup* BodySetup = HullMesh->GetBodySetup())
            {
                if (BodySetup->CollisionTraceFlag == CTF_UseComplexAsSimple)
                {
                    UE_LOG(LogTemp, Error,
                        TEXT("[DronePhysics] Pawn=%s Mesh=%s uses ComplexAsSimple collision! Author intentional simple collision for stable simulation."),
                        *GetName(), *HullMesh->GetName());
                }
                else if (BodySetup->AggGeom.GetElementCount() == 0)
                {
                    UE_LOG(LogTemp, Warning,
                        TEXT("[DronePhysics] Pawn=%s Mesh=%s has 0 simple collision shapes. Physics/collision behavior may be unstable."),
                        *GetName(), *HullMesh->GetName());
                }
            }
        }

        if (PhysicsProfile.bOverrideHullMassProperties)
        {
            MeshComp->SetMassOverrideInKg(NAME_None, FMath::Max(PhysicsProfile.HullMassKg, 0.1f), true);
            MeshComp->SetCenterOfMass(PhysicsProfile.CenterOfMassOffsetCm);
            if (FBodyInstance* BI = MeshComp->GetBodyInstance())
            {
                BI->InertiaTensorScale = PhysicsProfile.InertiaTensorScale;
                BI->UpdateMassProperties();
                BI->bStartAwake = true;
                BI->SleepFamily = ESleepFamily::Custom;
                BI->CustomSleepThresholdMultiplier = 0.f;
            }
        }

        MeshComp->SetLinearDamping(FMath::Max(PhysicsProfile.LinearDamping, 0.f));
        MeshComp->SetAngularDamping(FMath::Max(PhysicsProfile.AngularDamping, 0.f));
    }
}

void ADronePawn::ApplyThrusterDamageModel(bool bScaleMaxThrustWithHealth, float MinDegradedThrustFraction)
{
    TArray<UThrusterComponent*> Thrusters;
    GetComponents<UThrusterComponent>(Thrusters);
    for (UThrusterComponent* Thruster : Thrusters)
    {
        if (Thruster)
        {
            Thruster->bScaleMaxThrustWithHealth = bScaleMaxThrustWithHealth;
            Thruster->MinDegradedThrustFraction = FMath::Clamp(MinDegradedThrustFraction, 0.f, 1.f);
        }
    }
}

float ADronePawn::GetHullMassKg() const
{
    if (MeshComp && MeshComp->IsSimulatingPhysics())
    {
        return MeshComp->GetMass();
    }
    return PhysicsProfile.HullMassKg;
}

float ADronePawn::GetConnectedAssembliesMassKg() const
{
    float ConnectedMass = 0.f;
    TArray<UThrusterComponent*> Thrusters;
    GetComponents<UThrusterComponent>(Thrusters);
    for (const UThrusterComponent* Thr : Thrusters)
    {
        if (Thr && !Thr->IsDetached())
        {
            if (Thr->ThrusterAssemblyActor && Thr->ThrusterAssemblyActor->ThrusterPhysicsBody)
            {
                ConnectedMass += Thr->ThrusterAssemblyActor->GetAssemblyMassKg();
            }
            else if (Thr->CollisionProxy && Thr->CollisionProxy->IsSimulatingPhysics())
            {
                ConnectedMass += Thr->CollisionProxy->GetMass();
            }
        }
    }
    return ConnectedMass;
}

float ADronePawn::GetTotalCoupledSystemMassKg() const
{
    return GetHullMassKg() + GetConnectedAssembliesMassKg();
}

float ADronePawn::GetNavigationEnvelopeRadiusCm() const
{
    return FMath::Max(PhysicsProfile.CollisionEnvelopeRadiusCm, 20.f);
}

void ADronePawn::MarkInferenceUpdated(double WorldTimeSec)
{
    LastInferenceTimestampSec = WorldTimeSec;
}

void ADronePawn::ToggleTelemetryDashboard()
{
    UWorld* World = GetWorld();
    if (!World)
    {
        return;
    }

    if (!ActiveDashboardWidget || !IsValid(ActiveDashboardWidget))
    {
        APlayerController* PC = UGameplayStatics::GetPlayerController(World, 0);
        if (!PC)
        {
            return;
        }
        ActiveDashboardWidget = CreateWidget<UDroneTelemetryDashboardWidget>(PC, UDroneTelemetryDashboardWidget::StaticClass());
        if (ActiveDashboardWidget)
        {
            ActiveDashboardWidget->BindToDrone(this);
            ActiveDashboardWidget->AddToViewport(10);
            ActiveDashboardWidget->SetDashboardVisible(true);
        }
        return;
    }

    ActiveDashboardWidget->ToggleDashboardVisibility();
}

void ADronePawn::ToggleReelHUD()
{
    UWorld* World = GetWorld();
    if (!World)
    {
        return;
    }

    if (!ActiveReelHUDWidget || !IsValid(ActiveReelHUDWidget))
    {
        APlayerController* PC = UGameplayStatics::GetPlayerController(World, 0);
        if (!PC)
        {
            return;
        }
        ActiveReelHUDWidget = CreateWidget<UDroneReelHUDWidget>(PC, UDroneReelHUDWidget::StaticClass());
        if (ActiveReelHUDWidget)
        {
            ActiveReelHUDWidget->bAutoBindToViewTarget = false; // stay on THIS drone
            ActiveReelHUDWidget->BindToDrone(this);
            ActiveReelHUDWidget->AddToViewport(5);
        }
        return;
    }

    ActiveReelHUDWidget->ToggleHUD();
}

void ADronePawn::ToggleTelemetryRecording()
{
    UDroneTelemetrySamplerComponent* Sampler = FindComponentByClass<UDroneTelemetrySamplerComponent>();
    if (!Sampler)
    {
        Sampler = NewObject<UDroneTelemetrySamplerComponent>(this, TEXT("RuntimeTelemetrySampler"));
        Sampler->RegisterComponent();
    }
    if (Sampler->IsRecording())
    {
        Sampler->StopAndFlushRecording();
    }
    else
    {
        Sampler->StartRecording();
    }
}

UPawnMovementComponent* ADronePawn::GetMovementComponent() const
{
    return MovementComp;
}

UDroneWeaponComponent* ADronePawn::GetWeaponComponent() const
{
    const EObjectFlags InvalidFlags = RF_ClassDefaultObject | RF_ArchetypeObject;

    if (WeaponComp && WeaponComp->GetOwner() == this && !WeaponComp->HasAnyFlags(InvalidFlags))
    {
        return WeaponComp;
    }

    if (UDroneWeaponComponent* RuntimeComp = FindComponentByClass<UDroneWeaponComponent>())
    {
        if (RuntimeComp->GetOwner() == this && !RuntimeComp->HasAnyFlags(InvalidFlags))
        {
            // Keep cached pointer aligned with runtime instance for BT/AI lookups.
            const_cast<ADronePawn*>(this)->WeaponComp = RuntimeComp;
            return RuntimeComp;
        }
    }

    return nullptr;
}

float ADronePawn::TakeDamage(float DamageAmount, FDamageEvent const& DamageEvent,
    AController* EventInstigator, AActor* DamageCauser)
{
    // 1. Only process damage on the Server
    if (GetLocalRole() != ROLE_Authority) return 0.f;
    if (bIsDead) return 0.f;

    const float ActualDamage = Super::TakeDamage(DamageAmount, DamageEvent, EventInstigator, DamageCauser);
    
    if (ActualDamage <= 0.f || !DamageEvent.IsOfType(FPointDamageEvent::ClassID))
    {
        return ActualDamage;
    }

    const FPointDamageEvent* PointDamage = static_cast<const FPointDamageEvent*>(&DamageEvent);
    UPrimitiveComponent* HitComp = PointDamage ? PointDamage->HitInfo.GetComponent() : nullptr;

    if (!HitComp) return ActualDamage;

    FVector ShotSourceLocation = FVector::ZeroVector;
    AActor* ShotSourceActor = nullptr;

    if (DamageCauser)
    {
        ShotSourceLocation = DamageCauser->GetActorLocation();
        ShotSourceActor = DamageCauser;
    }
    else if (EventInstigator && EventInstigator->GetPawn())
    {
        ShotSourceLocation = EventInstigator->GetPawn()->GetActorLocation();
        ShotSourceActor = EventInstigator->GetPawn();
    }
    else
    {
        const FVector BackwardDirection = PointDamage->ShotDirection.GetSafeNormal();
        ShotSourceLocation = PointDamage->HitInfo.ImpactPoint - BackwardDirection * 1000.f;
    }

    if (ADroneAIController* DroneController = Cast<ADroneAIController>(GetController()))
    {
        DroneController->ReportDamageSense(ShotSourceLocation, ShotSourceActor);
    }

    // 2. Check if the hit component is one of our assigned thruster spheres
    TArray<UThrusterComponent*> Thrusters;
    GetComponents<UThrusterComponent>(Thrusters);
    for (UThrusterComponent* Thruster : Thrusters)
    {
        // OwnsHitComponent returns (LinkedMesh == HitComp)
        if (Thruster && Thruster->OwnsHitComponent(HitComp))
        {
            Thruster->ApplyNormalizedDamage(0.f, PointDamage->ShotDirection, ActualDamage, PointDamage->HitInfo.ImpactPoint);
            return ActualDamage; // Consume damage so it doesn't hit the body too
        }
    }

    // 3. Fallback: Hit the authoritative hull physics body
    UPrimitiveComponent* PhysicsBody = GetPhysicsBody();
    if (PhysicsBody && HitComp == PhysicsBody)
    {
        PhysicsBody->AddImpulseAtLocation(PointDamage->ShotDirection * BodyDamageImpulseStrength, PointDamage->HitInfo.ImpactPoint);
        ModifyBodyHealth(-ActualDamage);
    }

    return ActualDamage;
}

void ADronePawn::ResetBodyHealth()
{
    BodyHealth = BodyMaxHealth;
    bLethalEventPending = false;
    PendingLethalReason = NAME_None;
    PendingImpactDeathReason = NAME_None;
    GroundHazardTimeSec = 0.f;
}

void ADronePawn::ModifyBodyHealth(float Delta)
{
    if (bIsDead)
    {
        return;
    }

    BodyHealth = FMath::Clamp(BodyHealth + Delta, 0.f, BodyMaxHealth);
    if (BodyHealth <= 0.f)
    {
        Die(TEXT("BodyDestroyed"));
    }
}

void ADronePawn::Tick(float DeltaSeconds)
{
    Super::Tick(DeltaSeconds);

    if (!HasAuthority() || bIsDead)
    {
        return;
    }

    if (!PendingImpactDeathReason.IsNone())
    {
        const FName Reason = PendingImpactDeathReason;
        PendingImpactDeathReason = NAME_None;
        Die(Reason);
        if (bIsDead)
        {
            return;
        }
    }

    // Actors tick in TG_PrePhysics: this is the velocity before this frame's collisions resolve.
    if (UPrimitiveComponent* PhysBody = GetPhysicsBody())
    {
        PreStepLinearVelocity = PhysBody->GetPhysicsLinearVelocity();
    }

    TickGroundHazard(DeltaSeconds);
}

int32 ADronePawn::GetLostThrusterCount() const
{
    if (!MovementComp)
    {
        return 0;
    }
    int32 Lost = 0;
    for (int32 SlotIdx = 0; SlotIdx < DroneSchemaConstants::NumThrusterSlots; ++SlotIdx)
    {
        Lost += MovementComp->IsSlotOperational(SlotIdx) ? 0 : 1;
    }
    return Lost;
}

bool ADronePawn::IsFragile() const
{
    return bApplyFragilityRules && GetLostThrusterCount() >= FMath::Max(MinLostThrustersForFragility, 1);
}

void ADronePawn::OnHullHit(UPrimitiveComponent* HitComponent, AActor* OtherActor, UPrimitiveComponent* OtherComp,
    FVector NormalImpulse, const FHitResult& Hit)
{
    if (!HasAuthority() || bIsDead || !PendingImpactDeathReason.IsNone() || !IsFragile() || OtherActor == this)
    {
        return;
    }

    // Own thruster debris and projectiles (which apply their own damage) never count as crashes.
    if (const ADroneThrusterAssembly* Assembly = Cast<ADroneThrusterAssembly>(OtherActor))
    {
        if (Assembly->GetOwner() == this)
        {
            return;
        }
    }
    if (Cast<ADroneProjectile>(OtherActor))
    {
        return;
    }

    FVector Normal = Hit.ImpactNormal;
    if (Normal.IsNearlyZero())
    {
        Normal = NormalImpulse.GetSafeNormal();
    }
    if (Normal.IsNearlyZero())
    {
        return;
    }

    // Closing speed along the contact normal; another drone's velocity counts (head-on collisions add up).
    FVector OtherVelocity = FVector::ZeroVector;
    if (Cast<ADronePawn>(OtherActor) && OtherComp && OtherComp->IsSimulatingPhysics())
    {
        OtherVelocity = OtherComp->GetPhysicsLinearVelocity();
    }
    const float ImpactSpeed = FMath::Abs(FVector::DotProduct(PreStepLinearVelocity - OtherVelocity, Normal.GetSafeNormal()));

    if (ImpactSpeed >= LethalImpactSpeedCmSec)
    {
        UE_LOG(LogTemp, Log, TEXT("[Drone] %s fatal impact with %s at %.0f cm/s (lost thrusters: %d)"),
            *GetName(), OtherActor ? *OtherActor->GetName() : TEXT("world"), ImpactSpeed, GetLostThrusterCount());
        PendingImpactDeathReason = TEXT("HighSpeedImpact");
    }
}

bool ADronePawn::IsTouchingGround() const
{
    const UPrimitiveComponent* PhysBody = GetPhysicsBody();
    UWorld* World = GetWorld();
    if (!PhysBody || !World)
    {
        return false;
    }

    static constexpr float ProbeRadiusCm = 15.f;
    const float HalfHeight = FMath::Max(PhysicsProfile.CollisionEnvelopeExtentsCm.Z, ProbeRadiusCm);
    const FVector Start = PhysBody->GetCenterOfMass();
    const FVector End = Start - FVector(0.f, 0.f, HalfHeight + GroundCheckMarginCm);

    FCollisionQueryParams Params(SCENE_QUERY_STAT(DroneGroundHazardProbe), false, this);
    TArray<UThrusterComponent*> Thrusters;
    GetComponents<UThrusterComponent>(Thrusters);
    for (const UThrusterComponent* Thr : Thrusters)
    {
        if (Thr && Thr->ThrusterAssemblyActor)
        {
            Params.AddIgnoredActor(Thr->ThrusterAssemblyActor);
        }
    }

    FCollisionObjectQueryParams ObjectParams;
    ObjectParams.AddObjectTypesToQuery(ECC_WorldStatic);
    ObjectParams.AddObjectTypesToQuery(ECC_WorldDynamic);

    FHitResult GroundHit;
    return World->SweepSingleByObjectType(GroundHit, Start, End, FQuat::Identity, ObjectParams,
        FCollisionShape::MakeSphere(ProbeRadiusCm), Params);
}

void ADronePawn::TickGroundHazard(float DeltaSeconds)
{
    UPrimitiveComponent* PhysBody = GetPhysicsBody();
    if (!PhysBody || !IsFragile() || GroundDamagePerSec <= 0.f)
    {
        GroundHazardTimeSec = 0.f;
        return;
    }

    const float TiltDeg = FMath::RadiansToDegrees(FMath::Acos(FMath::Clamp(PhysBody->GetUpVector().Z, -1.f, 1.f)));
    const bool bFlipped = TiltDeg >= GroundFlippedTiltDeg;
    const bool bStuck = PhysBody->GetPhysicsLinearVelocity().Size() < GroundStuckSpeedCmSec;

    // Cheap checks first; the sweep only runs when flipped or slow.
    if ((bFlipped || bStuck) && IsTouchingGround())
    {
        GroundHazardTimeSec += DeltaSeconds;
        if (GroundHazardTimeSec >= GroundDamageGraceSec)
        {
            ModifyBodyHealth(-GroundDamagePerSec * DeltaSeconds);
        }
    }
    else
    {
        GroundHazardTimeSec = 0.f;
    }
}

bool ADronePawn::ConsumeLethalEvent(FName& OutReason)
{
    if (!bLethalEventPending)
    {
        return false;
    }
    OutReason = PendingLethalReason;
    bLethalEventPending = false;
    PendingLethalReason = NAME_None;
    return true;
}

void ADronePawn::Die(FName Reason)
{
    if (!HasAuthority() || bIsDead)
    {
        return;
    }

    if (!bDeathEnabled)
    {
        // Training: record once; the training manager ends the episode and resets the drone.
        if (!bLethalEventPending)
        {
            bLethalEventPending = true;
            PendingLethalReason = Reason;
        }
        return;
    }

    bIsDead = true;
    DeathReason = Reason;
    BodyHealth = 0.f;
    UE_LOG(LogTemp, Log, TEXT("[Drone] %s died (%s)"), *GetName(), *Reason.ToString());

    // 1. Stop every brain driving this pawn: BT / perception, then the live policy.
    if (ADroneAIController* DroneAI = Cast<ADroneAIController>(GetController()))
    {
        DroneAI->HandleControlledPawnDeath();
    }
    else if (AAIController* GenericAI = Cast<AAIController>(GetController()))
    {
        if (UBrainComponent* Brain = GenericAI->GetBrainComponent())
        {
            Brain->StopLogic(TEXT("Pawn died"));
        }
        GenericAI->StopMovement();
    }
    if (RegisteredGameplayManager)
    {
        RegisteredGameplayManager->UnregisterDrone(this);
    }

    if (WeaponComp)
    {
        WeaponComp->StopAttack();
        WeaponComp->ForceResetState();
        WeaponComp->SetComponentTickEnabled(false);
    }

    if (MovementComp)
    {
        TArray<float> ZeroThrottles;
        ZeroThrottles.Init(0.f, DroneSchemaConstants::NumThrusterSlots);
        MovementComp->SetDesiredThrottles(ZeroThrottles);
        MovementComp->SetManualTestOverride(true); // Blocks any late policy action writes.
        MovementComp->SetComponentTickEnabled(false);
    }

    // 2. Explosion: blow every thruster off and push the debris outward.
    UPrimitiveComponent* PhysBody = GetPhysicsBody();
    const FVector BlastOrigin = PhysBody ? PhysBody->GetCenterOfMass() : GetActorLocation();

    TArray<UThrusterComponent*> Thrusters;
    GetComponents<UThrusterComponent>(Thrusters);
    for (UThrusterComponent* Thruster : Thrusters)
    {
        if (!Thruster)
        {
            continue;
        }
        Thruster->DetachAndFall();
        if (ExplosionDebrisVelocityCmSec > 0.f && Thruster->ThrusterAssemblyActor && Thruster->ThrusterAssemblyActor->ThrusterPhysicsBody
            && Thruster->ThrusterAssemblyActor->ThrusterPhysicsBody->IsSimulatingPhysics())
        {
            Thruster->ThrusterAssemblyActor->ThrusterPhysicsBody->AddRadialImpulse(
                BlastOrigin, ExplosionDebrisRadiusCm, ExplosionDebrisVelocityCmSec, ERadialImpulseFalloff::RIF_Constant, true);
        }
    }

    Multicast_PlayBodyExplosionFx();

    if (!bHideHullOnDeath && PhysBody && PhysBody->IsSimulatingPhysics() && ExplosionDebrisVelocityCmSec > 0.f)
    {
        PhysBody->AddAngularImpulseInDegrees(FMath::VRand() * 360.f, NAME_None, true);
    }
    ApplyDeathPresentationLocal(); // Clients run it from OnRep_IsDead.

    OnDroneDied.Broadcast(this, Reason);

    // 3. Release the AI controller (unpossess + destroy for non-player controllers).
    DetachFromControllerPendingDestroy();

    if (DeathDestroyDelaySec > 0.f)
    {
        SetLifeSpan(DeathDestroyDelaySec);
    }
}

void ADronePawn::OnRep_IsDead()
{
    if (bIsDead)
    {
        ApplyDeathPresentationLocal();
    }
}

void ADronePawn::ApplyDeathPresentationLocal()
{
    TArray<UThrusterComponent*> Thrusters;
    GetComponents<UThrusterComponent>(Thrusters);
    for (UThrusterComponent* Thruster : Thrusters)
    {
        if (Thruster)
        {
            Thruster->StopExhaustVfx();
        }
    }

    if (!bHideHullOnDeath)
    {
        return;
    }

    // Hide every visual on the pawn except Niagara (the fallback explosion component may still be playing).
    TArray<UPrimitiveComponent*> Primitives;
    GetComponents<UPrimitiveComponent>(Primitives);
    for (UPrimitiveComponent* Prim : Primitives)
    {
        if (Prim && !Prim->IsA<UNiagaraComponent>())
        {
            Prim->SetVisibility(false, false);
        }
    }
    TArray<ULightComponent*> Lights;
    GetComponents<ULightComponent>(Lights);
    for (ULightComponent* Light : Lights)
    {
        if (Light)
        {
            Light->SetVisibility(false, false);
        }
    }

    if (UPrimitiveComponent* PhysBody = GetPhysicsBody())
    {
        PhysBody->SetCollisionEnabled(ECollisionEnabled::NoCollision);
        if (HasAuthority())
        {
            PhysBody->SetSimulatePhysics(false);
        }
    }
}

namespace
{
    static float PrepareMovementForManualTest(ADronePawn* Pawn, UDroneMovementComponent* MovementComp, bool bEnsureLiftIfIdle)
    {
        if (!MovementComp->HasValidFourSlotLayout())
        {
            MovementComp->ValidateAndBuildSlotTable();
        }
        MovementComp->SetManualTestOverride(true);
        MovementComp->SetDrawDebugForces(true);

        if (UPrimitiveComponent* PhysBody = Pawn->GetPhysicsBody())
        {
            PhysBody->WakeRigidBody();
        }

        float AppliedThrottle = MovementComp->GetAverageAbsDesiredThrottle();
        if (bEnsureLiftIfIdle && AppliedThrottle < 0.01f)
        {
            AppliedThrottle = MovementComp->ComputeHoverTrimThrottle();
            TArray<float> HoverThrottles;
            HoverThrottles.Init(AppliedThrottle, DroneSchemaConstants::NumThrusterSlots);
            MovementComp->SetDesiredThrottles(HoverThrottles);
        }
        return AppliedThrottle;
    }
}

// REMOVE : temp test function to apply thrust from console command
void ADronePawn::TestThrust(float Power)
{
    UE_LOG(LogTemp, Warning, TEXT("Exec Function Called with Power: %f"), Power);
    if (!MovementComp)
    {
        return;
    }

    PrepareMovementForManualTest(this, MovementComp, false);

    TArray<float> DebugThrottles;
    DebugThrottles.Init(FMath::Clamp(Power, 0.f, 1.f), DroneSchemaConstants::NumThrusterSlots);
    MovementComp->SetDesiredThrottles(DebugThrottles);

    if (GEngine)
    {
        GEngine->AddOnScreenDebugMessage(-1, 5.f, FColor::Cyan, FString::Printf(TEXT("Testing Thrust: %.2f"), Power));
    }
}

void ADronePawn::TestYawRotation(float Direction)
{
    if (!MovementComp)
    {
        return;
    }

    //const float AppliedThrottle = PrepareMovementForManualTest(this, MovementComp, FMath::Abs(Direction) > KINDA_SMALL_NUMBER);
    MovementComp->SetYawInput(Direction);

    const FString Msg = FString::Printf(
        TEXT("TestYawRotation(%.2f)| LayoutValid=%s"),
        Direction, MovementComp->HasValidFourSlotLayout() ? TEXT("YES") : TEXT("NO"));
    UE_LOG(LogTemp, Warning, TEXT("%s"), *Msg);
    if (GEngine)
    {
        GEngine->AddOnScreenDebugMessage(-1, 5.f, FColor::Yellow, Msg);
    }
}

void ADronePawn::TestPitchRotation(float Direction)
{
    if (!MovementComp)
    {
        return;
    }

    MovementComp->SetPitchInput(Direction);

    const FString Msg = FString::Printf(
        TEXT("TestPitchRotation(%.2f) | LayoutValid=%s"),
        Direction, MovementComp->HasValidFourSlotLayout() ? TEXT("YES") : TEXT("NO"));
    UE_LOG(LogTemp, Warning, TEXT("%s"), *Msg);
    if (GEngine)
    {
        GEngine->AddOnScreenDebugMessage(-1, 5.f, FColor::Green, Msg);
    }
}

void ADronePawn::TestDetachThruster(FString ThrusterSlot)
{
    if (!HasAuthority())
    {
        UE_LOG(LogTemp, Warning,
            TEXT("TestDetachThruster must be executed on the server."));
        return;
    }

    const FString Slot = ThrusterSlot.ToUpper();

    EDroneThrusterSlot TargetSlot = EDroneThrusterSlot::Auto;

    if (Slot == TEXT("FL"))
        TargetSlot = EDroneThrusterSlot::FrontLeft;
    else if (Slot == TEXT("FR"))
        TargetSlot = EDroneThrusterSlot::FrontRight;
    else if (Slot == TEXT("BL"))
        TargetSlot = EDroneThrusterSlot::BackLeft;
    else if (Slot == TEXT("BR"))
        TargetSlot = EDroneThrusterSlot::BackRight;
    else
    {
        UE_LOG(LogTemp, Error,
            TEXT("Invalid thruster slot '%s'. Use FL, FR, BL, or BR."),
            *ThrusterSlot);
        return;
    }

    TArray<UThrusterComponent*> Thrusters;
    GetComponents<UThrusterComponent>(Thrusters);

    for (UThrusterComponent* Thruster : Thrusters)
    {
        if (!Thruster || Thruster->GetResolvedSlotId() != TargetSlot)
        {
            continue;
        }

        if (Thruster->IsDetached())
        {
            UE_LOG(LogTemp, Warning,
                TEXT("Thruster %s is already detached."),
                *ThrusterSlot);
            return;
        }

        UE_LOG(LogTemp, Warning,
            TEXT("TestDetachThruster: Detaching %s | Health=%.2f"),
            *ThrusterSlot,
            Thruster->Health);

        // Use the actual damage lifecycle.
        Thruster->TakeThrusterDamage(Thruster->Health + 1.f);

        return;
    }

    UE_LOG(LogTemp, Error,
        TEXT("TestDetachThruster: Could not find thruster slot %s."),
        *ThrusterSlot);
}

void ADronePawn::StopManualTest()
{
    if (!MovementComp)
    {
        return;
    }

    TArray<float> ZeroThrottles;
    ZeroThrottles.Init(0.f, DroneSchemaConstants::NumThrusterSlots);
    MovementComp->SetDesiredThrottles(ZeroThrottles);
    MovementComp->SetYawInput(0.f);
    MovementComp->SetPitchInput(0.f);
    MovementComp->SetDrawDebugForces(false);
    MovementComp->SetManualTestOverride(false);

    if (GEngine)
    {
        GEngine->AddOnScreenDebugMessage(-1, 4.f, FColor::White, TEXT("Manual Test Stopped (AI/Policy control restored)"));
    }
}

void ADronePawn::Multicast_PlayBodyExplosionFx_Implementation()
{
    PlayBodyExplosionFxLocal();
}

void ADronePawn::SetBodyExplosionVfx(UNiagaraComponent* InNiagaraComp)
{
    BodyExplosionNiagaraComponent = InNiagaraComp;
}

void ADronePawn::PlayBodyExplosionFxLocal()
{
    if (GetNetMode() == NM_DedicatedServer || !GetWorld())
    {
        return;
    }

    const UPrimitiveComponent* PhysBody = GetPhysicsBody();
    const FVector Location = PhysBody ? PhysBody->GetComponentLocation() : GetActorLocation();

    if (ExplosionVfxSystem)
    {
        // Fire-and-forget at the location so the effect outlives the pawn (hidden / destroyed after death).
        UNiagaraFunctionLibrary::SpawnSystemAtLocation(GetWorld(), ExplosionVfxSystem, Location, FRotator::ZeroRotator,
            ExplosionVfxScale, true, true, ENCPoolMethod::None, true);
    }
    else if (BodyExplosionNiagaraComponent)
    {
        BodyExplosionNiagaraComponent->DeactivateImmediate();
        BodyExplosionNiagaraComponent->Activate(true);
    }

    if (ExplosionSound)
    {
        UGameplayStatics::PlaySoundAtLocation(this, ExplosionSound, Location);
    }
}

void ADronePawn::SetCommanderTargetLocation(const FVector& NewTarget)
{
	CommanderTargetLocation = NewTarget;
	bHasCommanderTarget = true;
}

void ADronePawn::ClearCommanderTarget()
{
	bHasCommanderTarget = false;
	ClearCommanderLookAtTarget();
}

void ADronePawn::SetCommanderLookAtActor(AActor* InActor)
{
	CommanderLookAtActor = InActor;
	bHasCommanderLookAt = true;
}

void ADronePawn::SetCommanderLookAtVector(const FVector& LookAtTarget)
{
	CommanderLookAtVector = LookAtTarget;
	CommanderLookAtActor = nullptr;
	bHasCommanderLookAt = true;
}

void ADronePawn::ClearCommanderLookAtTarget()
{
	bHasCommanderLookAt = false;
	CommanderLookAtActor = nullptr;
}

bool ADronePawn::GetCommanderLookAtTarget(FVector& OutLookAtTarget) const
{
	if (!bHasCommanderLookAt) return false;

	if (CommanderLookAtActor)
	{
		OutLookAtTarget = CommanderLookAtActor->GetActorLocation();
	}
	else
	{
		OutLookAtTarget = CommanderLookAtVector;
	}
	return true;
}

void ADronePawn::ResetCommanderState()
{
	// Hard-clear all commander pilot state so no stale world-space vectors
	// survive episode boundaries or PIE session restarts.
	bHasCommanderTarget = 0;
	CommanderTargetLocation = FVector::ZeroVector;
	bHasCommanderLookAt = 0;
	CommanderLookAtVector = FVector::ZeroVector;
	CommanderLookAtActor = nullptr;
	// Also clear any BT-imposed speed limit so training episodes start clean.
	ClearCommanderSpeedLimit();
}

void ADronePawn::SetCommanderSpeedLimit(float MaxCmSec)
{
	CommanderSpeedLimit = FMath::Max(0.f, MaxCmSec);
	bHasSpeedLimit = true;
}

void ADronePawn::ClearCommanderSpeedLimit()
{
	CommanderSpeedLimit = 0.f;
	bHasSpeedLimit = false;
}