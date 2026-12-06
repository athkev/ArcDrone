#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "DroneProjectile.generated.h"

class USphereComponent;
class UProjectileMovementComponent;
class UNiagaraSystem;
class UDroneWeaponComponent;

/** Server-authoritative projectile; movement replicates to clients. Impact triggers FX multicast on source weapon. */
UCLASS()
class MYPROJECT_API ADroneProjectile : public AActor
{
	GENERATED_BODY()

public:
	ADroneProjectile();

	virtual void BeginPlay() override;

	/** Server-only setup after SpawnActor (called only with authority). */
	void InitializeFlight(FVector ShootDirection, float InSpeed, float InDamage, float MaxFlightSeconds,
		UDroneWeaponComponent* InSourceWeapon);

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Projectile")
	USphereComponent* CollisionComp;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Projectile")
	UProjectileMovementComponent* ProjectileMovement;

	/** Optional trail spawned attached on all machines (assign on BP or parent). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Projectile|FX")
	UNiagaraSystem* TrailSystem = nullptr;

protected:
	UFUNCTION()
	void OnProjectileHit(UPrimitiveComponent* HitComponent, AActor* OtherActor, UPrimitiveComponent* OtherComp,
		FVector NormalImpulse, const FHitResult& Hit);

private:
	float Damage = 10.f;

	UPROPERTY()
	UDroneWeaponComponent* SourceWeapon = nullptr;

	void SpawnTrailIfNeeded();
};
