#pragma once

#include "CoreMinimal.h"
#include "Components/SceneComponent.h"
#include "DroneControlContract.h"
#include "ThrusterComponent.generated.h"

class ADroneThrusterAssembly;
class UPrimitiveComponent;
class UStaticMeshComponent;
class UNiagaraComponent;
class UNiagaraSystem;

UCLASS(ClassGroup=(Custom), BlueprintType, Blueprintable, ShowCategories=(Transform, Mobility), meta=(BlueprintSpawnableComponent))
class MYPROJECT_API UThrusterComponent : public USceneComponent
{
	GENERATED_BODY()

public:
	UThrusterComponent();

	virtual void BeginPlay() override;
	virtual void TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction) override;
	virtual void GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const override;

	/** Explicit stable slot ID for this thruster (FL, FR, BL, BR). Auto resolves from component name. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Thruster")
	EDroneThrusterSlot SlotId = EDroneThrusterSlot::Auto;

	UFUNCTION(BlueprintPure, Category = "Drone|Thruster")
	EDroneThrusterSlot GetResolvedSlotId() const;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ThrusterAssembly")
	bool bUseConstrainedAssemblyActor = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ThrusterAssembly")
	TSubclassOf<ADroneThrusterAssembly> ThrusterAssemblyClass;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ThrusterAssembly", meta = (ClampMin = "0.05"))
	float AssemblyMassKg = 1.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ThrusterAssembly")
	FVector AssemblyCollisionExtentCm = FVector(12.f, 12.f, 8.f);

	/**
	 * When true, the spawned Thruster Assembly body has no collision while attached: it ignores the world, the hull,
	 * pawns and traces (projectiles / impact hits will then strike the hull instead of the thruster). The body still
	 * simulates, so its mass and the fixed constraint keep acting on the drone. Applied on spawn and every reset.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ThrusterAssembly")
	bool bAssemblyNoCollision = false;

	/** When true, the assembly also has no collision after detaching (debris falls through the world). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ThrusterAssembly", meta = (EditCondition = "bAssemblyNoCollision"))
	bool bAssemblyNoCollisionWhenDetached = false;

	// -------------------------------------------------------------------------
	// Easy Pivot & Thruster-Center Force Origin Setup
	// -------------------------------------------------------------------------

	/**
	 * When true (default), this ThrusterComponent's own origin in the Blueprint viewport IS the gimbal hinge pivot
	 * (just place Comp_Thruster* at the hinge joint). GimbalPivotLocalOffset adds on top if non-zero.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal|Pivot")
	bool bUseComponentOriginAsGimbalPivot = true;

	/** Optional fine offset (cm) in ThrusterComponent local space from component origin to the hinge pivot. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal|Pivot")
	FVector GimbalPivotLocalOffset = FVector::ZeroVector;

	/** Optional explicit SceneComponent/Arrow placed at the gimbal hinge pivot (overrides component origin if set). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal|Pivot")
	USceneComponent* OptionalGimbalPivotComponent = nullptr;

	UFUNCTION(BlueprintCallable, Category = "Drone|Gimbal|Pivot")
	void SetGimbalPivotComponent(USceneComponent* InPivotComp);

	/**
	 * When true (default), automatically detects the center of the thruster/circle from LinkedMesh's
	 * static-mesh bounding-box center (or CollisionProxy bounds) relative to the hinge pivot.
	 * Thrust force is applied at that circle center, swinging around the hinge pivot!
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal|Pivot")
	bool bAutoDetectThrustCenterFromVisualMesh = true;

	/**
	 * Manual offset (cm) in pivot-local space from the hinge pivot to the thruster/circle center
	 * (used when bAutoDetectThrustCenterFromVisualMesh is false or no mesh/proxy is assigned).
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal|Pivot")
	FVector ThrustCenterLocalOffsetFromPivot = FVector::ZeroVector;

	/** Optional explicit SceneComponent/Arrow placed at the thruster/circle center (overrides auto-detect if set). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal|Pivot")
	USceneComponent* OptionalThrustCenterComponent = nullptr;

	UFUNCTION(BlueprintCallable, Category = "Drone|Gimbal|Pivot")
	void SetThrustCenterComponent(USceneComponent* InCenterComp);

	/** Effective resolved offset (cm) from the hinge pivot to the thruster/circle center where force is applied. */
	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category = "Drone|Gimbal|Pivot")
	FVector ResolvedThrustCenterOffsetFromPivot = FVector::ZeroVector;

	/** Toggle visual gimbal pivot articulation (for performance/isolation profiling without altering physics). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal")
	bool bEnableVisualGimbalAnimation = true;

	/** Draws debug markers for Pivot (Cyan), Thruster Circle Center (Green), and Thrust Vector (Yellow). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal|Debug")
	bool bDrawGimbalDebug = false;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|ThrusterAssembly")
	float DetachExtraImpulseStrength = 80.f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, ReplicatedUsing = OnRep_ThrusterAssemblyActor, Category = "Drone|ThrusterAssembly")
	ADroneThrusterAssembly* ThrusterAssemblyActor = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX")
	UNiagaraSystem* SmokeVfxAssetOverride = nullptr;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Thruster")
	UStaticMeshComponent* LinkedMesh = nullptr;

	UFUNCTION(BlueprintCallable, Category = "Drone|Thruster")
	void SetLinkedMesh(UStaticMeshComponent* InMesh);

	UFUNCTION(BlueprintCallable, Category = "Drone|Thruster")
	void SetThrusterSmokeVfx(UNiagaraComponent* InNiagaraComp);

	UFUNCTION(BlueprintCallable, Category = "Drone|Thruster")
	void SetThrusterVfx(UNiagaraComponent* InNiagaraComp);

	// -------------------------------------------------------------------------
	// Exhaust VFX (scales with throttle, emits opposite the thrust direction)
	// -------------------------------------------------------------------------

	/**
	 * Exhaust Niagara system. Spawned on the thruster assembly under the gimbal pivot so it follows the gimbal.
	 * Default orientation: the component's local +Z points along the exhaust (opposite the thrust, i.e. "down" at
	 * hover), so author the emitter to fire along local +Z or adjust ExhaustRotationOffset. Leave empty to disable.
	 * Ignored when ExhaustPlacementComponent provides an asset.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX|Exhaust")
	UNiagaraSystem* ExhaustVfxAsset = nullptr;

	/**
	 * Optional Niagara component placed on the drone Blueprint as a placement/asset reference (like the smoke VFX):
	 * its asset and transform relative to the gimbal pivot are copied to the assembly; the original is deactivated.
	 */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX|Exhaust")
	UNiagaraComponent* ExhaustPlacementComponent = nullptr;

	UFUNCTION(BlueprintCallable, Category = "Drone|VFX|Exhaust")
	void SetThrusterExhaustVfx(UNiagaraComponent* InNiagaraComp);

	/** Offset (cm, gimbal-pivot space) from the thrust center for the default exhaust placement. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX|Exhaust")
	FVector ExhaustLocalOffset = FVector::ZeroVector;

	/** Extra rotation applied on top of the default "local +Z = exhaust direction" orientation. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX|Exhaust")
	FRotator ExhaustRotationOffset = FRotator::ZeroRotator;

	/** Niagara user float set every tick to the smoothed throttle [0..1] (create "User.Throttle" in the system). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX|Exhaust")
	FName ExhaustThrottleParameterName = TEXT("Throttle");

	/** Below this smoothed throttle the exhaust stops emitting (existing particles fade out naturally). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX|Exhaust", meta = (ClampMin = "0.0", ClampMax = "1.0"))
	float ExhaustMinThrottle = 0.03f;

	/** Also stretch the exhaust component along its exhaust axis (local Z) with throttle. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX|Exhaust")
	bool bScaleExhaustWithThrottle = true;

	/** Local Z scale at ExhaustMinThrottle and at full throttle. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX|Exhaust", meta = (ClampMin = "0.0"))
	float ExhaustLengthScaleMin = 0.3f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX|Exhaust", meta = (ClampMin = "0.0"))
	float ExhaustLengthScaleMax = 1.0f;

	/** Visual smoothing speed for the throttle driving the exhaust (FInterpTo speed). 0 = no smoothing. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX|Exhaust", meta = (ClampMin = "0.0"))
	float ExhaustThrottleSmoothingSpeed = 15.f;

	/** Authority: latest applied throttle [0..1] for the exhaust (called by the movement component every tick). */
	void SetVisualThrottle(float Throttle);

	/** Immediately stops the exhaust (detach / failure / death). */
	void StopExhaustVfx();

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Thruster")
	UPrimitiveComponent* CollisionProxy = nullptr;

	/** Stationary world transform of the hinge pivot. */
	UFUNCTION(BlueprintPure, Category = "Drone|Gimbal|Pivot")
	FTransform GetGimbalPivotWorldTransform() const;

	/** World location of the thruster/circle center for arbitrary yaw+pitch gimbal angles (deg) around the pivot. */
	FVector GetThrustApplicationWorldLocationForAnglesDeg(float YawGimbalDeg, float PitchGimbalDeg) const;

	/** Current world location of the thruster/circle center where thrust is applied. */
	UFUNCTION(BlueprintPure, Category = "Drone|Gimbal|Pivot")
	FVector GetThrustApplicationWorldLocation() const;

	/** Returns the safe unit Axis-1 (Yaw/Lateral) gimbal axis in pivot-local space. */
	FVector GetSafeLocalGimbalAxis() const;

	/** Returns the safe unit Axis-2 (Pitch) gimbal axis in pivot-local space (orthogonalized vs Up & Axis-1). */
	FVector GetSafeLocalPitchGimbalAxis() const;

	/** Returns the safe unit Axis-1 (Yaw/Lateral) gimbal axis in world space. */
	FVector GetSafeWorldGimbalAxis() const;

	/** Returns the safe unit Axis-2 (Pitch) gimbal axis in world space. */
	FVector GetSafeWorldPitchGimbalAxis() const;

	/** Combined local gimbal quaternion around the hinge pivot for (YawDeg, PitchDeg). */
	FQuat GetCombinedLocalGimbalQuatForAnglesDeg(float YawGimbalDeg, float PitchGimbalDeg) const;

	/** Computes world thrust direction for Yaw+Pitch gimbal angles (deg) from the stationary pivot frame. */
	FVector GetThrustVectorForAnglesDeg(float YawGimbalDeg, float PitchGimbalDeg) const;

	/** Backward-compatible single-angle overload (Yaw only). */
	FVector GetThrustVectorForAngleDeg(float GimbalAngleDeg) const;

	/** Returns the current direction of thrust in world space from numeric Yaw+Pitch gimbal angles. */
	UFUNCTION(BlueprintPure, Category = "Drone|Thruster")
	FVector GetCurrentThrustVector() const;

	/** Set both Yaw [-1,1] and Pitch [-1,1] gimbal targets. */
	void SetGimbalTargets(float YawAlpha, float PitchAlpha);

	/** Set the Yaw gimbal target [-1, 1] (preserves Pitch target). */
	void SetGimbalTarget(float TargetAlpha);

	/** Set the Pitch gimbal target [-1, 1] (preserves Yaw target). */
	void SetPitchGimbalTarget(float PitchAlpha);

	/** Immediately syncs both gimbal angles to MovementComponent's applied commands when instant actuator mode is active. */
	void SyncGimbalAnglesFromAlphas(float AppliedYawAlpha, float AppliedPitchAlpha);

	/** Backward-compatible single-axis sync. */
	void SyncGimbalAngleFromAlpha(float AppliedAlpha);

	UFUNCTION(BlueprintPure, Category = "Drone|Gimbal")
	float GetCurrentGimbalAngleDeg() const { return CurrentGimbalAngle; }

	UFUNCTION(BlueprintPure, Category = "Drone|Gimbal")
	float GetCurrentPitchGimbalAngleDeg() const { return CurrentPitchGimbalAngle; }

	UFUNCTION(BlueprintPure, Category = "Drone|Gimbal")
	float GetTargetGimbalAlpha() const { return TargetGimbalAlpha; }

	UFUNCTION(BlueprintPure, Category = "Drone|Gimbal")
	float GetTargetPitchGimbalAlpha() const { return TargetPitchGimbalAlpha; }

	/** Maximum force this thruster can apply (UE force units: kg*cm/s^2). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Thruster")
	float MaxThrust = 1000.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Thruster")
	float MaxHealth = 50.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="Thruster")
	float Health = 50.0f;

	UPROPERTY(VisibleAnywhere, BlueprintReadOnly, Category="Thruster")
	float CurrentHealth = 1.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Thruster|Damage")
	bool bScaleMaxThrustWithHealth = true;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Thruster|Damage", meta=(ClampMin="0.0", ClampMax="1.0"))
	float MinDegradedThrustFraction = 0.25f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category="Thruster")
	float DamageImpulseStrength = 5000.0f;

	/** When true, prevents ResetForTraining and detachment from overriding LinkedMesh/CollisionProxy collision settings. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Thruster")
	bool bLockCollisionSettings = false;

	/** Axis 1 (Yaw/Lateral): rotates around local Forward (X) to tilt thrust left/right. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal")
	FVector GimbalAxis = FVector(1.f, 0.f, 0.f);

	/** Axis 2 (Pitch): rotates around local Right (Y) to tilt thrust forward/back. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal")
	FVector GimbalAxisPitch = FVector(0.f, 1.f, 0.f);

	/** Max rotation in degrees for Axis 1 (Yaw/Lateral). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal")
	float MaxGimbalAngle = 15.0f;

	/** Max rotation in degrees for Axis 2 (Pitch). */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal")
	float MaxPitchGimbalAngle = 15.0f;

	/** Speed of the gimbal servo in degrees per second. */
	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|Gimbal")
	float GimbalInterpSpeed = 300.0f;

	UPROPERTY(EditAnywhere, BlueprintReadWrite, Category = "Drone|VFX")
	UNiagaraComponent* SmokeNiagaraComponent = nullptr;

	UFUNCTION(BlueprintPure, Category = "Drone|Thruster")
	float GetEffectiveThrustAuthorityNormalized() const;

	float GetAppliedThrust(float Throttle) const;
	void ResetForTraining();

	UFUNCTION(BlueprintPure, Category = "Drone|Thruster")
	bool IsDetached() const { return bIsDetached; }

	UFUNCTION(BlueprintPure, Category = "Drone|Thruster")
	bool IsOperational() const { return !bIsDetached && CurrentHealth > 0.f; }

	bool OwnsHitComponent(UPrimitiveComponent* HitComp) const;
	void ApplyNormalizedDamage(float NormalizedAmount, FVector ImpulseDir, float RawDamage, FVector HitLocation);
	void TakeThrusterDamage(float Damage);
	void FailThruster();
	void DetachAndFall();

private:
	void ConfigureAssemblyPresentation();
	void ResolveThrustCenterOffsetFromPivot();
	FTransform GetAssemblyBodyWorldTransform() const;
	void SpawnOrSyncThrusterAssembly();
	void DisableLegacyPawnComponentsForAssembly();
	UPrimitiveComponent* ResolveAuthoritativeHullBody() const;
	void DetachAndFallFromPreHealth(float PreDetachHealthForSmokeLatch);
	void RefreshNormalizedHealth();
	void UpdateVisualGimbalPresentation();
	void CacheLinkedMeshTransform();
	void UpdateSmokeVfxFromHealth();
	void ApplySmokeVfxActive(bool bEnable);
	void ConfigureExhaustPresentation();
	void UpdateExhaustVfx(float DeltaTime);
	FTransform ComputeExhaustRelativeToPivot() const;

	/** Authority-side latest throttle; clients read ReplicatedThrottle instead. */
	float VisualThrottle = 0.f;
	float SmoothedExhaustThrottle = 0.f;

	float CurrentGimbalAngle = 0.0f;
	float TargetGimbalAlpha = 0.0f;
	float CurrentPitchGimbalAngle = 0.0f;
	float TargetPitchGimbalAlpha = 0.0f;

	FQuat InitialLinkedMeshRelativeQuat = FQuat::Identity;
	bool bInitialMeshRotCached = false;
	bool bHasThrusterBegunPlay = false;
	FTransform InitialLinkedMeshRelativeTransform = FTransform::Identity;

	UPROPERTY()
	USceneComponent* OriginalLinkedMeshParent = nullptr;

	UPROPERTY()
	UPrimitiveComponent* CachedHullBody = nullptr;

protected:
	UPROPERTY(ReplicatedUsing = OnRep_bIsDetached)
	bool bIsDetached = false;

	UFUNCTION()
	void OnRep_bIsDetached();

	UFUNCTION()
	void OnRep_ThrusterAssemblyActor();

	UPROPERTY(ReplicatedUsing = OnRep_ReplicatedGimbalTarget)
	uint8 ReplicatedGimbalTarget = 127;

	UPROPERTY(ReplicatedUsing = OnRep_ReplicatedPitchGimbalTarget)
	uint8 ReplicatedPitchGimbalTarget = 127;

	UPROPERTY(ReplicatedUsing = OnRep_ReplicatedSmokeActive)
	bool ReplicatedSmokeActive = false;

	/** Quantized throttle [0..255] so clients can drive the exhaust VFX. */
	UPROPERTY(Replicated)
	uint8 ReplicatedThrottle = 0;

	UFUNCTION()
	void OnRep_ReplicatedGimbalTarget();

	UFUNCTION()
	void OnRep_ReplicatedPitchGimbalTarget();

	UFUNCTION()
	void OnRep_ReplicatedSmokeActive();
};
