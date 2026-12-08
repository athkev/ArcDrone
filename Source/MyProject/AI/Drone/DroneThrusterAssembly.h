#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Actor.h"
#include "DroneControlContract.h"
#include "DroneThrusterAssembly.generated.h"

class UBoxComponent;
class UPhysicsConstraintComponent;
class USceneComponent;
class UStaticMeshComponent;
class UPrimitiveComponent;
class UNiagaraComponent;
class UNiagaraSystem;
class UThrusterComponent;

/**
 * Replicated physical thruster assembly actor.
 *
 * Architecture:
 * - ThrusterPhysicsBody (simulating rigid body root) carries real mass/collision/inertia and
 *   is coupled to the drone hull's MeshComp via FixedConstraint while attached.
 * - GimbalVisualPivot (non-physical scene pivot at the authored hinge point) rotates the entire
 *   visible thruster housing/propeller mesh (WholeThrusterVisual) without ever rotating or
 *   rebuilding the simulating rigid body.
 * - On detachment/failure, FixedConstraint breaks once on authority, point velocity V_body + Omega x R
 *   is transferred, and this actor becomes an independent falling debris body with its last gimbal pose.
 */
UCLASS()
class MYPROJECT_API ADroneThrusterAssembly : public AActor
{
	GENERATED_BODY()

public:
	ADroneThrusterAssembly();

	virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;
	virtual float TakeDamage(float DamageAmount, struct FDamageEvent const& DamageEvent,
		AController* EventInstigator, AActor* DamageCauser) override;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "ThrusterAssembly")
	UBoxComponent* ThrusterPhysicsBody = nullptr;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "ThrusterAssembly")
	UPhysicsConstraintComponent* FixedConstraint = nullptr;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "ThrusterAssembly")
	USceneComponent* GimbalVisualPivot = nullptr;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "ThrusterAssembly")
	UStaticMeshComponent* WholeThrusterVisual = nullptr;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "ThrusterAssembly")
	UNiagaraComponent* SmokeVfxComponent = nullptr;

	/** Initializes visual mesh, material, pivot offset relative to ThrusterPhysicsBody, and optional smoke VFX system. */
	void ConfigureVisualPresentation(
		UStaticMesh* VisualMesh,
		const TArray<UMaterialInterface*>& Materials,
		const FVector& PivotOffsetInAssemblyBody,
		const FTransform& VisualRelativeToPivot,
		UNiagaraSystem* SmokeAsset,
		const FTransform& SmokeRelativeTransform);

	/** Authority: couples this assembly's physics body to HullBody at MountWorldTransform via FixedConstraint. */
	void AttachAndConstrainToHull(
		UPrimitiveComponent* HullBody,
		UThrusterComponent* InOwnerThruster,
		EDroneThrusterSlot InSlotId,
		const FTransform& MountWorldTransform,
		float MassKg,
		const FVector& CollisionExtentCm);

	/**
	 * Authority: breaks the fixed constraint once, transfers inherited point velocity (V_body + Omega x R),
	 * and transitions this assembly into independent falling debris.
	 */
	void ReleaseConstraintAndDetach(
		const FVector& InheritedPointVelocity,
		const FVector& ExtraDetachLinearImpulse,
		const FVector& ExtraDetachAngularImpulseDeg);

	/**
	 * Authority: deterministically disables debris simulation, teleports to mount transform,
	 * zeroes velocity, restores mass/collision/visual pose, and recreates the fixed constraint.
	 */
	void ResetAssemblyToMount(
		UPrimitiveComponent* HullBody,
		const FTransform& MountWorldTransform,
		float MassKg,
		const FVector& CollisionExtentCm);

	/** Presentation-only update of GimbalVisualPivot. Never mutates ThrusterPhysicsBody. */
	void SetVisualGimbalRotation(const FQuat& PivotRelativeQuat);

	/** Presentation-only update of smoke VFX active state. */
	void SetSmokeActive(bool bEnable);

	bool IsAssemblyDetached() const { return bAssemblyDetached; }
	float GetAssemblyMassKg() const { return ConfiguredMassKg; }
	UThrusterComponent* GetOwnerThruster() const { return OwnerThruster.Get(); }

protected:
	UFUNCTION()
	void OnRep_AssemblyDetached();

	void ConfigureConstraintSettings(UPrimitiveComponent* HullBody);
	void ApplyAttachedCollisionState();
	void ApplyDetachedDebrisCollisionState();

	UPROPERTY(ReplicatedUsing = OnRep_AssemblyDetached)
	bool bAssemblyDetached = false;

	UPROPERTY(Replicated)
	EDroneThrusterSlot SlotId = EDroneThrusterSlot::FrontLeft;

	UPROPERTY(Transient)
	TWeakObjectPtr<UThrusterComponent> OwnerThruster;

	UPROPERTY(Transient)
	TWeakObjectPtr<UPrimitiveComponent> ConstrainedHullBody;

	float ConfiguredMassKg = 1.0f;
	FVector ConfiguredExtentCm = FVector(12.f, 12.f, 8.f);
	FTransform AuthoredVisualRelativeTransform = FTransform::Identity;
};
