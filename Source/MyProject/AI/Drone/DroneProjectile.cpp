#include "DroneProjectile.h"
#include "DroneWeaponComponent.h"
#include "Components/SphereComponent.h"
#include "GameFramework/DamageType.h"
#include "GameFramework/Pawn.h"
#include "GameFramework/ProjectileMovementComponent.h"
#include "Kismet/GameplayStatics.h"
#include "Kismet/GameplayStatics.h"
#include "NiagaraFunctionLibrary.h"
#include "NiagaraSystem.h"

ADroneProjectile::ADroneProjectile()
{
	PrimaryActorTick.bCanEverTick = false;

	CollisionComp = CreateDefaultSubobject<USphereComponent>(TEXT("Collision"));
	CollisionComp->InitSphereRadius(12.f);
	CollisionComp->SetCollisionProfileName(TEXT("BlockAllDynamic"));
	CollisionComp->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
	CollisionComp->SetNotifyRigidBodyCollision(true);
	CollisionComp->CanCharacterStepUpOn = ECB_No;
	RootComponent = CollisionComp;

	ProjectileMovement = CreateDefaultSubobject<UProjectileMovementComponent>(TEXT("ProjectileMovement"));
	ProjectileMovement->UpdatedComponent = CollisionComp;
	ProjectileMovement->InitialSpeed = 0.f;
	ProjectileMovement->MaxSpeed = 80000.f;
	ProjectileMovement->bRotationFollowsVelocity = true;
	ProjectileMovement->bShouldBounce = false;
	ProjectileMovement->ProjectileGravityScale = 0.f;

	SetReplicates(true);
	SetReplicateMovement(true);
	bAlwaysRelevant = false;

	CollisionComp->OnComponentHit.AddDynamic(this, &ADroneProjectile::OnProjectileHit);
}

void ADroneProjectile::BeginPlay()
{
	Super::BeginPlay();
	SpawnTrailIfNeeded();
}

void ADroneProjectile::InitializeFlight(FVector ShootDirection, float InSpeed, float InDamage, float InMaxFlightSeconds,
	UDroneWeaponComponent* InSourceWeapon)
{
	Damage = InDamage;
	SourceWeapon = InSourceWeapon;

	const FVector Dir = ShootDirection.GetSafeNormal();
	if (!Dir.IsNearlyZero())
	{
		SetActorRotation(Dir.Rotation());
	}

	if (ProjectileMovement)
	{
		ProjectileMovement->Velocity = Dir * InSpeed;
		ProjectileMovement->Activate(true);
	}

	const float Lifespan = FMath::Clamp(InMaxFlightSeconds, 0.25f, 30.f);
	SetLifeSpan(Lifespan);

	if (AActor* OwningWeaponActor = GetOwner())
	{
		CollisionComp->IgnoreActorWhenMoving(OwningWeaponActor, true);
	}
}

void ADroneProjectile::SpawnTrailIfNeeded()
{
	if (!TrailSystem || !CollisionComp)
	{
		return;
	}

	UNiagaraFunctionLibrary::SpawnSystemAttached(
		TrailSystem,
		CollisionComp,
		NAME_None,
		FVector::ZeroVector,
		FRotator::ZeroRotator,
		EAttachLocation::SnapToTarget,
		true);
}

void ADroneProjectile::OnProjectileHit(UPrimitiveComponent* HitComponent, AActor* OtherActor, UPrimitiveComponent* OtherComp,
	FVector NormalImpulse, const FHitResult& Hit)
{
	if (!HasAuthority())
	{
		return;
	}

	AActor* WeaponOwner = SourceWeapon ? SourceWeapon->GetOwner() : nullptr;
	APawn* OwnerPawn = Cast<APawn>(WeaponOwner);

	if (OtherActor && OwnerPawn && OtherActor != WeaponOwner)
	{
		if (APawn* HitPawn = Cast<APawn>(OtherActor))
		{
			if (HitPawn->IsPlayerControlled())
			{
				const FVector ShotDirection = ProjectileMovement ? ProjectileMovement->Velocity.GetSafeNormal() : GetActorForwardVector();
				AController* InstigatorController = OwnerPawn->GetController();
				UGameplayStatics::ApplyPointDamage(
					HitPawn,
					Damage,
					ShotDirection,
					Hit,
					InstigatorController,
					WeaponOwner,
					UDamageType::StaticClass());
			}
		}
	}

	if (SourceWeapon)
	{
		SourceWeapon->Multicast_PlayWeaponImpactFx(Hit.ImpactPoint, Hit.ImpactNormal);
		SourceWeapon->MulticastPlayImpactSound(Hit.ImpactPoint);
	}

	Destroy();
}
