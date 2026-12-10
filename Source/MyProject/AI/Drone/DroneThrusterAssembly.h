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

	/** Exhaust VFX, child of GimbalVisualPivot so it follows the gimbal. Auto-activate off. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "ThrusterAssembly")
	UNiagaraComponent* ExhaustVfxComponent = nullptr;

	/** Sets the exhaust asset and its transform relative to the gimbal pivot (null asset disables the exhaust). */
	void ConfigureExhaustPresentation(UNiagaraSystem* ExhaustAsset, const FTransform& ExhaustRelativeToPivot);

	/**
	 * Presentation-only exhaust update. bEmit=false deactivates (particles fade out) unless bImmediate.
	 * Throttle is written to the Niagara user float ParamName; LengthScale stretches the component's local Z.
	 */
	void SetExhaustState(bool bEmit, float Throttle, FName ParamName, float LengthScale, bool bImmediate = false);

	/**
	 * Authority: collision options for the assembly body. "No collision" keeps the body physics-simulated (so the
	 * constraint, mass and inertia still act on the hull) but ignores every channel: no contacts and no traces/hits.
	 * Re-applies the current collision state immediately.
	 */
	void SetCollisionOptions(bool bInNoCollisionWhileAttached, bool bInNoCollisionWhenDetached);

	bool IsAssemblyDetached() const { return bAssemblyDetached; }
	float GetAssemblyMassKg() const { return ConfiguredMassKg; }
	UThrusterComponent* GetOwnerThruster() const { return OwnerThruster.Get(); }

protected:
	UFUNCTION()
	void OnRep_AssemblyDetached();

	void ConfigureConstraintSettings(UPrimitiveComponent* HullBody);
	void ApplyAttachedCollisionState();
	void ApplyDetachedDebrisCollisionState();

	/** Physics stays enabled (required for a simulated, constrained body) but every channel is ignored. */
	void ApplyIgnoreAllCollisionState();

	UPROPERTY(ReplicatedUsing = OnRep_AssemblyDetached)
	bool bAssemblyDetached = false;

	UPROPERTY(Replicated)
	bool bNoCollisionWhileAttached = false;

	UPROPERTY(Replicated)
	bool bNoCollisionWhenDetached = false;

	UPROPERTY(Replicated)
	EDroneThrusterSlot SlotId = EDroneThrusterSlot::FrontLeft;

	UPROPERTY(Transient)
	TWeakObjectPtr<UThrusterComponent> OwnerThruster;

	UPROPERTY(Transient)
	TWeakObjectPtr<UPrimitiveComponent> ConstrainedHullBody;

	/** Authored exhaust scale (from placement); throttle stretches its Z on top of this. */
	FVector ExhaustBaseScale = FVector::OneVector;
	bool bHasExhaustAsset = false;

	float ConfiguredMassKg = 1.0f;
	FVector ConfiguredExtentCm = FVector(12.f, 12.f, 8.f);
	FTransform AuthoredVisualRelativeTransform = FTransform::Identity;
};
