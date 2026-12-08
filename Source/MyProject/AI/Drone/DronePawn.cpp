#include "DronePawn.h"
#include "ThrusterComponent.h"
#include "DroneSensorComponent.h"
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
#include "Net/UnrealNetwork.h"
#include "NiagaraComponent.h"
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

    if (UDroneSensorComponent* Sensor = FindComponentByClass<UDroneSensorComponent>())
    {
        Sensor->DroneRadius = GetNavigationEnvelopeRadiusCm();
        Sensor->EnvelopeExtentsCm = PhysicsProfile.CollisionEnvelopeExtentsCm;
        Sensor->bUseDirectionalEnvelope = PhysicsProfile.bUseDirectionalSensorEnvelope;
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

void ADronePawn::ModifyBodyHealth(float Delta)
{
    const float PrevBodyHealth = BodyHealth;
    BodyHealth = FMath::Clamp(BodyHealth + Delta, 0.f, BodyMaxHealth);

    if (BodyHealth > 0.f)
    {
        return;
    }

    if (HasAuthority() && PrevBodyHealth > KINDA_SMALL_NUMBER)
    {
        Multicast_PlayBodyExplosionFx();
    }

    TArray<UThrusterComponent*> Thrusters;
    GetComponents<UThrusterComponent>(Thrusters);
    for (UThrusterComponent* Thruster : Thrusters)
    {
        if (Thruster)
        {
            Thruster->DetachAndFall();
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

    const float AppliedThrottle = PrepareMovementForManualTest(this, MovementComp, FMath::Abs(Direction) > KINDA_SMALL_NUMBER);
    MovementComp->SetPitchInput(Direction);

    const FString Msg = FString::Printf(
        TEXT("TestPitchRotation(%.2f) | Throttle=%.2f | LayoutValid=%s"),
        Direction, AppliedThrottle, MovementComp->HasValidFourSlotLayout() ? TEXT("YES") : TEXT("NO"));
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
    if (!BodyExplosionNiagaraComponent)
    {
        return;
    }

    BodyExplosionNiagaraComponent->DeactivateImmediate();
    BodyExplosionNiagaraComponent->Activate(true);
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