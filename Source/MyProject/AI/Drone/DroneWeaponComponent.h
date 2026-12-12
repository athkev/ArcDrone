#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "Sound/SoundBase.h"
#include "DroneProjectile.h"
#include "NiagaraSystem.h"
#include "DroneWeaponComponent.generated.h"

UENUM(BlueprintType)
enum class EDroneWeaponPhase : uint8
{
	Idle,
	Charging,
	Firing,
	Cooldown
};

UCLASS(ClassGroup=(Custom), meta=(BlueprintSpawnableComponent))
class MYPROJECT_API UDroneWeaponComponent : public USceneComponent
{
	GENERATED_BODY()

public:
	UDroneWeaponComponent();
	virtual void BeginPlay() override;

	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;
	virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;

	bool CanBeginAttack() const;
	bool StartAttack(AActor* InTargetActor);
	void StopAttack();

	UFUNCTION(BlueprintPure, Category = "Weapon")
	bool IsAttackActive() const;

	UFUNCTION(BlueprintPure, Category = "Weapon")
	bool IsCoolingDown() const { return WeaponPhase == EDroneWeaponPhase::Cooldown; }

	UFUNCTION(BlueprintPure, Category = "Weapon")
	EDroneWeaponPhase GetWeaponPhase() const { return WeaponPhase; }

	UFUNCTION(BlueprintPure, Category = "Weapon")
	float GetChargeProgress() const { return ChargeProgress; }

	UFUNCTION(BlueprintPure, Category = "Weapon")
	FVector GetAimLocation() const { return AimLocation; }

	UFUNCTION(BlueprintCallable, Category = "Weapon")
	void GetChargeLaserDirections(TArray<FVector>& OutDirections) const;

	/** Charge visuals / Niagara: muzzle point plus ray endpoints blocked by WeaponTraceChannel (matches obstacle collision). */
	UFUNCTION(BlueprintCallable, Category = "Weapon")
	void GetChargeLaserEndpoints(FVector& OutMuzzleWorld, TArray<FVector>& OutEndPointsWorld) const;

	/** World-space muzzle: this component's transform plus MuzzleLocalOffset (place the component at the barrel tip). */
	UFUNCTION(BlueprintPure, Category = "Weapon")
	FVector GetMuzzleWorldLocation() const;

	/** Optional fine offset (cm) in this component's local space from its origin to the muzzle. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon")
	FVector MuzzleLocalOffset = FVector::ZeroVector;

	UFUNCTION(BlueprintPure, Category = "Weapon")
	float GetMaxRange() const { return MaxRange; }

	UFUNCTION(NetMulticast, Unreliable)
	void Multicast_PlayWeaponMuzzleFx(FVector Location, FRotator Rotation);

	UFUNCTION(NetMulticast, Unreliable)
	void Multicast_PlayWeaponImpactFx(FVector Location, FVector ImpactNormal);

	UFUNCTION(NetMulticast, Unreliable)
	void MulticastPlayShotSound(const FVector& Location);

	UFUNCTION(NetMulticast, Unreliable)
	void MulticastPlayImpactSound(const FVector& Location);

	UFUNCTION(BlueprintPure, Category = "Weapon")
	float GetCooldownRemaining() const;

	UFUNCTION(BlueprintCallable, Category = "Weapon")
	void ForceResetState();

	/** Draw converging charge lasers (orange to red) and firing lines; runs on all net roles when phase is active. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon|Debug")
	bool bDrawChargeLasers = true;

	/** Aim point interpolation speed toward target (server only). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon", meta = (ClampMin = "0.1", UIMin = "0.1"))
	float AimInterpSpeed = 10.f;

protected:
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon")
	float CooldownSeconds = 2.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon")
	float ChargeDurationSeconds = 1.25f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon")
	float BurstDurationSeconds = 0.9f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon")
	float ShotsPerSecond = 8.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon")
	float ShotDamage = 8.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon")
	float MaxRange = 4000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon|Projectile")
	TSubclassOf<ADroneProjectile> ProjectileClass;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon|Projectile", meta = (ClampMin = "100.0"))
	float ProjectileSpeed = 5500.f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon|FX")
	UNiagaraSystem* MuzzleFlashSystem = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon|FX")
	UNiagaraSystem* ImpactFXSystem = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon")
	TEnumAsByte<ECollisionChannel> WeaponTraceChannel = ECC_Visibility;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon")
	float FireSpreadDegrees = 2.0f;

	/** Clamp firing direction to owner's forward cone; firing still continues when target is outside this cone. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon", meta = (ClampMin = "1.0", ClampMax = "179.0", UIMin = "1.0", UIMax = "120.0"))
	float MaxFireAngleDegrees = 60.f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon")
	float InitialChargeSpreadDegrees = 12.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon|Audio")
	USoundBase* ShotSound = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Weapon|Audio")
	USoundBase* ImpactSound = nullptr;

	UPROPERTY(Replicated, BlueprintReadOnly, Category = "Weapon")
	EDroneWeaponPhase WeaponPhase = EDroneWeaponPhase::Idle;

	UPROPERTY(Replicated, BlueprintReadOnly, Category = "Weapon")
	float ChargeProgress = 0.0f;

	UPROPERTY(Replicated, BlueprintReadOnly, Category = "Weapon")
	FVector AimLocation = FVector::ZeroVector;

private:
	TWeakObjectPtr<AActor> TargetActor;

	float CooldownElapsed = 0.0f;
	float ChargeElapsed = 0.0f;
	float BurstElapsed = 0.0f;
	float FireAccumulator = 0.0f;

	void EnterPhase(EDroneWeaponPhase NewPhase);
	void UpdateAimLocation(float DeltaSeconds);
	void FireProjectileShot();
	void DrawWeaponDebugVisuals();
	FVector GetConstrainedAimDirection(const FVector& Start, const FVector& DesiredDirection) const;
};

