#include "DroneWeaponComponent.h"
#include "DroneProjectile.h"
#include "DrawDebugHelpers.h"
#include "Math/Color.h"
#include "Engine/DamageEvents.h"
#include "Engine/World.h"
#include "GameFramework/Pawn.h"
#include "Kismet/GameplayStatics.h"
#include "NiagaraFunctionLibrary.h"
#include "Net/UnrealNetwork.h"

UDroneWeaponComponent::UDroneWeaponComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.bStartWithTickEnabled = true;
	SetIsReplicatedByDefault(true);
	bAutoActivate = true;
	SetComponentTickEnabled(true);
}

void UDroneWeaponComponent::BeginPlay()
{
	Super::BeginPlay();
	SetComponentTickEnabled(true);
	Activate(true);
}

void UDroneWeaponComponent::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
	Super::GetLifetimeReplicatedProps(OutLifetimeProps);

	DOREPLIFETIME(UDroneWeaponComponent, WeaponPhase);
	DOREPLIFETIME(UDroneWeaponComponent, ChargeProgress);
	DOREPLIFETIME(UDroneWeaponComponent, AimLocation);
}

bool UDroneWeaponComponent::CanBeginAttack() const
{
	return WeaponPhase == EDroneWeaponPhase::Idle;
}

bool UDroneWeaponComponent::StartAttack(AActor* InTargetActor)
{
	if (!GetOwner() || !GetOwner()->HasAuthority() || !CanBeginAttack())
	{
		return false;
	}

	TargetActor = InTargetActor;
	ChargeElapsed = 0.f;
	BurstElapsed = 0.f;
	FireAccumulator = 0.f;
	ChargeProgress = 0.f;
	UpdateAimLocation(0.f);
	EnterPhase(EDroneWeaponPhase::Charging);
	return true;
}

void UDroneWeaponComponent::StopAttack()
{
	if (!GetOwner() || !GetOwner()->HasAuthority())
	{
		return;
	}

	if (WeaponPhase == EDroneWeaponPhase::Charging || WeaponPhase == EDroneWeaponPhase::Firing)
	{
		EnterPhase(EDroneWeaponPhase::Cooldown);
	}
}

bool UDroneWeaponComponent::IsAttackActive() const
{
	return WeaponPhase == EDroneWeaponPhase::Charging || WeaponPhase == EDroneWeaponPhase::Firing;
}

float UDroneWeaponComponent::GetCooldownRemaining() const
{
	if (WeaponPhase != EDroneWeaponPhase::Cooldown)
	{
		return 0.f;
	}
	return FMath::Max(0.f, CooldownSeconds - CooldownElapsed);
}

void UDroneWeaponComponent::ForceResetState()
{
	if (!GetOwner() || !GetOwner()->HasAuthority())
	{
		return;
	}

	WeaponPhase = EDroneWeaponPhase::Idle;
	CooldownElapsed = 0.f;
	ChargeElapsed = 0.f;
	BurstElapsed = 0.f;
	FireAccumulator = 0.f;
	ChargeProgress = 0.f;
	TargetActor = nullptr;
	AimLocation = FVector::ZeroVector;
}

void UDroneWeaponComponent::GetChargeLaserDirections(TArray<FVector>& OutDirections) const
{
	OutDirections.Reset();

	const AActor* OwnerActor = GetOwner();
	if (!OwnerActor)
	{
		return;
	}

	const FVector Origin = OwnerActor->GetActorLocation();
	const FVector Forward = (AimLocation - Origin).GetSafeNormal();
	const float CurrentSpread = FMath::Lerp(InitialChargeSpreadDegrees, 0.0f, ChargeProgress);

	const FVector Offsets[4] =
	{
		FVector(CurrentSpread,  CurrentSpread, 0.f),
		FVector(CurrentSpread, -CurrentSpread, 0.f),
		FVector(-CurrentSpread, CurrentSpread, 0.f),
		FVector(-CurrentSpread,-CurrentSpread, 0.f)
	};

	for (const FVector& Offset : Offsets)
	{
		const FVector Direction = (Forward + OwnerActor->GetActorRightVector() * Offset.Y * 0.01f + OwnerActor->GetActorUpVector() * Offset.X * 0.01f).GetSafeNormal();
		OutDirections.Add(Direction);
	}
}

void UDroneWeaponComponent::GetChargeLaserEndpoints(FVector& OutMuzzleWorld, TArray<FVector>& OutEndPointsWorld) const
{
	OutEndPointsWorld.Reset();

	const AActor* OwnerActor = GetOwner();
	UWorld* World = GetWorld();
	if (!OwnerActor || !World)
	{
		OutMuzzleWorld = FVector::ZeroVector;
		return;
	}

	OutMuzzleWorld = OwnerActor->GetActorLocation() + OwnerActor->GetActorForwardVector() * 60.f + FVector(0.f, 0.f, 40.f);

	TArray<FVector> Dirs;
	GetChargeLaserDirections(Dirs);

	const float TraceLength = FMath::Min(MaxRange, 2500.f);

	FCollisionQueryParams Params(SCENE_QUERY_STAT(DroneChargeLaser), false, OwnerActor);
	Params.AddIgnoredActor(OwnerActor);

	for (const FVector& Dir : Dirs)
	{
		const FVector Normalized = Dir.GetSafeNormal();
		const FVector TraceEnd = OutMuzzleWorld + Normalized * TraceLength;

		FHitResult Hit;
		if (World->LineTraceSingleByChannel(Hit, OutMuzzleWorld, TraceEnd, WeaponTraceChannel, Params))
		{
			OutEndPointsWorld.Add(Hit.ImpactPoint);
		}
		else
		{
			OutEndPointsWorld.Add(TraceEnd);
		}
	}
}

void UDroneWeaponComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	if (!GetOwner())
	{
		return;
	}

	const bool bAuthority = GetOwner()->HasAuthority();
	if (bAuthority)
	{
		UpdateAimLocation(DeltaTime);
	}

	if (bAuthority)
	{
		switch (WeaponPhase)
		{
		case EDroneWeaponPhase::Idle:
			break;
		case EDroneWeaponPhase::Charging:
			ChargeElapsed += DeltaTime;
			ChargeProgress = ChargeDurationSeconds > 0.f ? FMath::Clamp(ChargeElapsed / ChargeDurationSeconds, 0.f, 1.f) : 1.f;
			if (ChargeElapsed >= ChargeDurationSeconds)
			{
				EnterPhase(EDroneWeaponPhase::Firing);
			}
			break;
		case EDroneWeaponPhase::Firing:
		{
			BurstElapsed += DeltaTime;
			FireAccumulator += DeltaTime;
			const float ShotInterval = ShotsPerSecond > 0.f ? 1.f / ShotsPerSecond : 0.f;

			if (ShotInterval > 0.f)
			{
				while (FireAccumulator >= ShotInterval)
				{
					FireAccumulator -= ShotInterval;
					FireProjectileShot();
				}
			}

			if (BurstElapsed >= BurstDurationSeconds)
			{
				EnterPhase(EDroneWeaponPhase::Cooldown);
			}
		}
			break;
		case EDroneWeaponPhase::Cooldown:
			CooldownElapsed += DeltaTime;
			if (CooldownElapsed >= CooldownSeconds)
			{
				EnterPhase(EDroneWeaponPhase::Idle);
			}
			break;
		default:
			break;
		}
	}

	if (bDrawChargeLasers && (WeaponPhase == EDroneWeaponPhase::Charging || WeaponPhase == EDroneWeaponPhase::Firing))
	{
		DrawWeaponDebugVisuals();
	}
}

void UDroneWeaponComponent::EnterPhase(EDroneWeaponPhase NewPhase)
{
	WeaponPhase = NewPhase;
	switch (WeaponPhase)
	{
	case EDroneWeaponPhase::Idle:
		CooldownElapsed = 0.f;
		ChargeProgress = 0.f;
		TargetActor = nullptr;
		AimLocation = FVector::ZeroVector;
		break;
	case EDroneWeaponPhase::Charging:
		ChargeElapsed = 0.f;
		ChargeProgress = 0.f;
		break;
	case EDroneWeaponPhase::Firing:
		BurstElapsed = 0.f;
		FireAccumulator = 0.f;
		ChargeProgress = 1.f;
		break;
	case EDroneWeaponPhase::Cooldown:
		CooldownElapsed = 0.f;
		break;
	default:
		break;
	}
}

void UDroneWeaponComponent::UpdateAimLocation(float DeltaSeconds)
{
	if (!TargetActor.IsValid())
	{
		return;
	}

	const FVector Desired = TargetActor->GetActorLocation();
	if (AimLocation.IsNearlyZero())
	{
		AimLocation = Desired;
		return;
	}

	const float Alpha = 1.f - FMath::Exp(-AimInterpSpeed * FMath::Max(0.f, DeltaSeconds));
	AimLocation = FMath::Lerp(AimLocation, Desired, FMath::Clamp(Alpha, 0.f, 1.f));
}

void UDroneWeaponComponent::FireProjectileShot()
{
	AActor* OwnerActor = GetOwner();
	APawn* OwnerPawn = Cast<APawn>(OwnerActor);
	UWorld* World = GetWorld();
	if (!OwnerActor || !OwnerPawn || !World)
	{
		return;
	}

	if (!ProjectileClass)
	{
		UE_LOG(LogTemp, Warning, TEXT("DroneWeaponComponent: ProjectileClass is not set. Assign ADroneProjectile (or BP child) on the weapon."));
		return;
	}

	const FVector Start = OwnerActor->GetActorLocation() + OwnerActor->GetActorForwardVector() * 60.f + FVector(0.f, 0.f, 40.f);
	const FVector DesiredDirection = (AimLocation - Start).GetSafeNormal();
	const FVector BaseDirection = GetConstrainedAimDirection(Start, DesiredDirection);
	const FVector ShotDirection = FMath::VRandCone(BaseDirection, FMath::DegreesToRadians(FireSpreadDegrees)).GetSafeNormal();

	Multicast_PlayWeaponMuzzleFx(Start, ShotDirection.Rotation());

	if (ShotSound)
	{
		MulticastPlayShotSound(Start);
	}

	FActorSpawnParameters SpawnParams;
	SpawnParams.Owner = OwnerActor;
	SpawnParams.Instigator = OwnerPawn;
	SpawnParams.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;

	ADroneProjectile* Projectile = World->SpawnActor<ADroneProjectile>(ProjectileClass, Start, ShotDirection.Rotation(), SpawnParams);
	if (!Projectile)
	{
		return;
	}

	const float FlightSeconds = ProjectileSpeed > KINDA_SMALL_NUMBER ? (MaxRange / ProjectileSpeed) + 2.f : 12.f;
	Projectile->InitializeFlight(ShotDirection, ProjectileSpeed, ShotDamage, FlightSeconds, this);
}

void UDroneWeaponComponent::DrawWeaponDebugVisuals()
{
	UWorld* World = GetWorld();
	if (!World)
	{
		return;
	}

	const FLinearColor ChargeLinear = FMath::Lerp(
		FLinearColor(FColor::Orange),
		FLinearColor(FColor::Red),
		ChargeProgress);
	const FColor ChargeColor = ChargeLinear.ToFColor(true);

	if (WeaponPhase == EDroneWeaponPhase::Charging)
	{
		FVector Muzzle;
		TArray<FVector> Ends;
		GetChargeLaserEndpoints(Muzzle, Ends);
		for (const FVector& End : Ends)
		{
			DrawDebugLine(World, Muzzle, End, ChargeColor, false, 0.05f, 0, 2.0f);
		}
	}
}

void UDroneWeaponComponent::Multicast_PlayWeaponMuzzleFx_Implementation(FVector Location, FRotator Rotation)
{
	if (!MuzzleFlashSystem || !GetWorld())
	{
		return;
	}

	UNiagaraFunctionLibrary::SpawnSystemAtLocation(GetWorld(), MuzzleFlashSystem, Location, Rotation, FVector(1.f), true);
}

void UDroneWeaponComponent::Multicast_PlayWeaponImpactFx_Implementation(FVector Location, FVector ImpactNormal)
{
	if (!ImpactFXSystem || !GetWorld())
	{
		return;
	}

	const FVector N = ImpactNormal.GetSafeNormal();
	const FRotator FxRotation = N.IsNearlyZero() ? FRotator::ZeroRotator : FRotationMatrix::MakeFromZ(N).Rotator();
	UNiagaraFunctionLibrary::SpawnSystemAtLocation(GetWorld(), ImpactFXSystem, Location, FxRotation, FVector(1.f), true);
}

FVector UDroneWeaponComponent::GetConstrainedAimDirection(const FVector& Start, const FVector& DesiredDirection) const
{
	const AActor* OwnerActor = GetOwner();
	if (!OwnerActor || DesiredDirection.IsNearlyZero())
	{
		return OwnerActor ? OwnerActor->GetActorForwardVector() : FVector::ForwardVector;
	}

	const FVector Forward = OwnerActor->GetActorForwardVector().GetSafeNormal();
	const FVector Desired = DesiredDirection.GetSafeNormal();
	const float Dot = FMath::Clamp(FVector::DotProduct(Forward, Desired), -1.f, 1.f);
	const float AngleRad = FMath::Acos(Dot);
	const float MaxAngleRad = FMath::DegreesToRadians(MaxFireAngleDegrees);

	if (AngleRad <= MaxAngleRad)
	{
		return Desired;
	}

	const FVector Axis = FVector::CrossProduct(Forward, Desired).GetSafeNormal();
	if (Axis.IsNearlyZero())
	{
		return Forward;
	}

	return FQuat(Axis, MaxAngleRad).RotateVector(Forward).GetSafeNormal();
}

void UDroneWeaponComponent::MulticastPlayShotSound_Implementation(const FVector& Location)
{
	if (ShotSound)
	{
		UGameplayStatics::PlaySoundAtLocation(this, ShotSound, Location);
	}
}

void UDroneWeaponComponent::MulticastPlayImpactSound_Implementation(const FVector& Location)
{
	if (ImpactSound)
	{
		UGameplayStatics::PlaySoundAtLocation(this, ImpactSound, Location);
	}
}

