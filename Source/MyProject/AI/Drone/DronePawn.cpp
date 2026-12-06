#include "DronePawn.h"
#include "ThrusterComponent.h"
#include "Components/LightComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/DamageEvents.h"
#include "Kismet/GameplayStatics.h"
#include "MyProject/AI/Learning/DroneGameplayManager.h"
#include "MyProject/AI/Drone/DroneAIController.h"
#include "MyProject/AI/Drone/DroneWeaponComponent.h"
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
    
    Super::Destroyed();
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

    // 3. Fallback: Hit the main body
    if (HitComp == MeshComp)
    {
        MeshComp->AddImpulseAtLocation(PointDamage->ShotDirection * BodyDamageImpulseStrength, PointDamage->HitInfo.ImpactPoint);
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

// REMOVE : temp test function to apply thrust from console command
void ADronePawn::TestThrust(float Power)
{
    UE_LOG(LogTemp, Warning, TEXT("Exec Function Called with Power: %f"), Power);
    if (MovementComp)
    {
        TArray<float> DebugThrottles;
        // Fill 4 slots (or however many thrusters you have)
        DebugThrottles.Init(Power, 4); 
        MovementComp->SetDesiredThrottles(DebugThrottles);
        
        GEngine->AddOnScreenDebugMessage(-1, 5.f, FColor::Red, FString::Printf(TEXT("Testing Thrust: %f"), Power));
    }
}

void ADronePawn::TestYawRotation(float Direction)
{
    if (MovementComp)
    {
        // Direction is the raw normalized yaw input (-1 to 1)
        // Apply through movement component interface, which handles sign and scaling.
        MovementComp->SetYawInput(Direction);
        GEngine->AddOnScreenDebugMessage(-1, 5.f, FColor::Red, FString::Printf(TEXT("Testing Yaw: %f"), Direction));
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