#include "ThrusterComponent.h"
#include "DroneMovementComponent.h"
#include "DronePawn.h"
#include "DroneThrusterAssembly.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "DrawDebugHelpers.h"
#include "Net/UnrealNetwork.h"
#include "NiagaraComponent.h"

UThrusterComponent::UThrusterComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	bEditableWhenInherited = true;
	SetIsReplicatedByDefault(true);

	MaxThrust = 1000.f;
	MaxHealth = 50.f;
	Health = MaxHealth;
	CurrentHealth = 1.f;
	DamageImpulseStrength = 5000.f;
	ThrusterAssemblyClass = ADroneThrusterAssembly::StaticClass();
}

void UThrusterComponent::ConfigureAssemblyPresentation()
{
    if (!ThrusterAssemblyActor || !IsValid(ThrusterAssemblyActor))
    {
        return;
    }

    ResolveThrustCenterOffsetFromPivot();

    const FTransform PivotWorld = GetGimbalPivotWorldTransform();

    UStaticMesh* VisualMesh = LinkedMesh
        ? LinkedMesh->GetStaticMesh()
        : nullptr;

    TArray<UMaterialInterface*> Materials;

    FTransform VisualRelToPivot = FTransform::Identity;

    if (LinkedMesh)
    {
        for (int32 i = 0; i < LinkedMesh->GetNumMaterials(); ++i)
        {
            Materials.Add(LinkedMesh->GetMaterial(i));
        }

        VisualRelToPivot =
            LinkedMesh->GetComponentTransform().GetRelativeTransform(PivotWorld);
    }

    const FVector PivotOffsetInAssemblyBody =
        -ResolvedThrustCenterOffsetFromPivot;

    UNiagaraSystem* SmokeAsset = SmokeVfxAssetOverride
        ? SmokeVfxAssetOverride
        : (SmokeNiagaraComponent
            ? SmokeNiagaraComponent->GetAsset()
            : nullptr);

    const FTransform SmokeRel =
        (SmokeNiagaraComponent && LinkedMesh)
        ? SmokeNiagaraComponent->GetComponentTransform().GetRelativeTransform(
            LinkedMesh->GetComponentTransform())
        : FTransform::Identity;

    ThrusterAssemblyActor->ConfigureVisualPresentation(
        VisualMesh,
        Materials,
        PivotOffsetInAssemblyBody,
        VisualRelToPivot,
        SmokeAsset,
        SmokeRel);

    ConfigureExhaustPresentation();
}

void UThrusterComponent::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
	Super::GetLifetimeReplicatedProps(OutLifetimeProps);
	DOREPLIFETIME(UThrusterComponent, bIsDetached);
	DOREPLIFETIME(UThrusterComponent, ReplicatedGimbalTarget);
	DOREPLIFETIME(UThrusterComponent, ReplicatedPitchGimbalTarget);
	DOREPLIFETIME(UThrusterComponent, ReplicatedSmokeActive);
	DOREPLIFETIME(UThrusterComponent, ThrusterAssemblyActor);
	DOREPLIFETIME(UThrusterComponent, ReplicatedThrottle);
}

EDroneThrusterSlot UThrusterComponent::GetResolvedSlotId() const
{
	if (SlotId != EDroneThrusterSlot::Auto)
	{
		return SlotId;
	}
	return FDroneControlContract::InferSlotFromComponentName(GetName());
}

UPrimitiveComponent* UThrusterComponent::ResolveAuthoritativeHullBody() const
{
	if (const ADronePawn* Drone = Cast<ADronePawn>(GetOwner()))
	{
		return Drone->GetPhysicsBody();
	}
	return GetOwner() ? Cast<UPrimitiveComponent>(GetOwner()->GetRootComponent()) : nullptr;
}

FTransform UThrusterComponent::GetGimbalPivotWorldTransform() const
{
	if (OptionalGimbalPivotComponent && IsValid(OptionalGimbalPivotComponent))
	{
		return FTransform(GetComponentRotation(), OptionalGimbalPivotComponent->GetComponentLocation(), FVector::OneVector);
	}

	if (bUseComponentOriginAsGimbalPivot && GimbalPivotLocalOffset.IsNearlyZero())
	{
		return FTransform(GetComponentRotation(), GetComponentLocation(), FVector::OneVector);
	}

	const FVector PivotWorldLoc = GetComponentTransform().TransformPosition(GimbalPivotLocalOffset);
	return FTransform(GetComponentRotation(), PivotWorldLoc, FVector::OneVector);
}

void UThrusterComponent::ResolveThrustCenterOffsetFromPivot()
{
	const FTransform PivotWorld = GetGimbalPivotWorldTransform();

	if (OptionalThrustCenterComponent && IsValid(OptionalThrustCenterComponent))
	{
		ResolvedThrustCenterOffsetFromPivot = PivotWorld.InverseTransformPositionNoScale(
			OptionalThrustCenterComponent->GetComponentLocation());
		return;
	}

	if (bAutoDetectThrustCenterFromVisualMesh)
	{
		if (LinkedMesh && LinkedMesh->GetStaticMesh())
		{
			// Exact geometric center of the thruster/circle from the StaticMesh bounding box,
			// transformed into world space and then into the hinge pivot's local space.
			const FVector MeshLocalCenter = LinkedMesh->GetStaticMesh()->GetBoundingBox().GetCenter();
			const FVector CenterWorld = LinkedMesh->GetComponentTransform().TransformPosition(MeshLocalCenter);
			ResolvedThrustCenterOffsetFromPivot = PivotWorld.InverseTransformPositionNoScale(CenterWorld);
			return;
		}

		if (CollisionProxy)
		{
			const FVector ProxyCenterWorld = CollisionProxy->Bounds.Origin;
			if (!ProxyCenterWorld.IsNearlyZero())
			{
				ResolvedThrustCenterOffsetFromPivot = PivotWorld.InverseTransformPositionNoScale(ProxyCenterWorld);
				return;
			}
		}
	}

	ResolvedThrustCenterOffsetFromPivot = ThrustCenterLocalOffsetFromPivot;
}

FTransform UThrusterComponent::GetAssemblyBodyWorldTransform() const
{
	const FTransform PivotWorld = GetGimbalPivotWorldTransform();
	const FVector AssemblyCenterWorld = PivotWorld.TransformPositionNoScale(ResolvedThrustCenterOffsetFromPivot);
	return FTransform(PivotWorld.GetRotation(), AssemblyCenterWorld);
}

void UThrusterComponent::BeginPlay()
{
	Super::BeginPlay();
	bHasThrusterBegunPlay = true;

	CachedHullBody = ResolveAuthoritativeHullBody();

	Health = FMath::Clamp(Health, 0.f, FMath::Max(MaxHealth, KINDA_SMALL_NUMBER));
	RefreshNormalizedHealth();

	bInitialMeshRotCached = false;
	CacheLinkedMeshTransform();
	ResolveThrustCenterOffsetFromPivot();

	if (bUseConstrainedAssemblyActor && GetOwner() && GetOwner()->HasAuthority())
	{
		SpawnOrSyncThrusterAssembly();
	}

	if (AActor* Owner = GetOwner())
	{
		if (UDroneMovementComponent* Movement = Owner->FindComponentByClass<UDroneMovementComponent>())
		{
			Movement->RegisterThruster(this);
		}
	}
}

void UThrusterComponent::SpawnOrSyncThrusterAssembly()
{
	UWorld* World = GetWorld();
	AActor* Owner = GetOwner();
	if (!World || !Owner || !Owner->HasAuthority())
	{
		return;
	}

	if (!CachedHullBody)
	{
		CachedHullBody = ResolveAuthoritativeHullBody();
	}

	ResolveThrustCenterOffsetFromPivot();
	const FTransform PivotWorld = GetGimbalPivotWorldTransform();
	const FTransform AssemblyBodyWorld = GetAssemblyBodyWorldTransform();

	if (!ThrusterAssemblyActor || !IsValid(ThrusterAssemblyActor))
	{
		UClass* SpawnClass = ThrusterAssemblyClass ? ThrusterAssemblyClass.Get() : ADroneThrusterAssembly::StaticClass();
		FActorSpawnParameters Params;
		Params.Owner = Owner;
		Params.Instigator = Cast<APawn>(Owner);
		Params.SpawnCollisionHandlingOverride = ESpawnActorCollisionHandlingMethod::AlwaysSpawn;

		ThrusterAssemblyActor = World->SpawnActor<ADroneThrusterAssembly>(
			SpawnClass,
			AssemblyBodyWorld.GetLocation(),
			AssemblyBodyWorld.GetRotation().Rotator(),
			Params);
	}

	if (!ThrusterAssemblyActor)
	{
		return;
	}

	// Transfer authored visual mesh & materials from LinkedMesh into WholeThrusterVisual.
	UStaticMesh* VisualMesh = LinkedMesh ? LinkedMesh->GetStaticMesh() : nullptr;
	TArray<UMaterialInterface*> Materials;
	FTransform VisualRelToPivot = FTransform::Identity;
	if (LinkedMesh)
	{
		const int32 NumMats = LinkedMesh->GetNumMaterials();
		for (int32 i = 0; i < NumMats; ++i)
		{
			Materials.Add(LinkedMesh->GetMaterial(i));
		}
		VisualRelToPivot = LinkedMesh->GetComponentTransform().GetRelativeTransform(PivotWorld);
	}

	// GimbalVisualPivot sits at -ResolvedThrustCenterOffsetFromPivot inside ThrusterPhysicsBody,
	// placing GimbalVisualPivot at the exact hinge pivot world location!
	const FVector PivotOffsetInAssemblyBody = -ResolvedThrustCenterOffsetFromPivot;

	if (CollisionProxy && !CollisionProxy->Bounds.BoxExtent.IsNearlyZero())
	{
		const FVector ProxyExtent = CollisionProxy->Bounds.BoxExtent;
		if (ProxyExtent.X > 2.f && ProxyExtent.Y > 2.f && ProxyExtent.Z > 2.f)
		{
			AssemblyCollisionExtentCm = ProxyExtent;
		}
	}

	UNiagaraSystem* SmokeAsset = SmokeVfxAssetOverride
		? SmokeVfxAssetOverride
		: (SmokeNiagaraComponent ? SmokeNiagaraComponent->GetAsset() : nullptr);
	const FTransform SmokeRel = (SmokeNiagaraComponent && LinkedMesh)
		? SmokeNiagaraComponent->GetComponentTransform().GetRelativeTransform(LinkedMesh->GetComponentTransform())
		: FTransform::Identity;

	ThrusterAssemblyActor->ConfigureVisualPresentation(
		VisualMesh,
		Materials,
		PivotOffsetInAssemblyBody,
		VisualRelToPivot,
		SmokeAsset,
		SmokeRel);

	ConfigureExhaustPresentation();

	ThrusterAssemblyActor->SetCollisionOptions(bAssemblyNoCollision, bAssemblyNoCollision && bAssemblyNoCollisionWhenDetached);

	ThrusterAssemblyActor->AttachAndConstrainToHull(
		CachedHullBody,
		this,
		GetResolvedSlotId(),
		AssemblyBodyWorld,
		AssemblyMassKg,
		AssemblyCollisionExtentCm);

	DisableLegacyPawnComponentsForAssembly();
}

void UThrusterComponent::DisableLegacyPawnComponentsForAssembly()
{
	if (LinkedMesh)
	{
		LinkedMesh->SetSimulatePhysics(false);
		LinkedMesh->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		LinkedMesh->SetCollisionProfileName(TEXT("NoCollision"));
		LinkedMesh->SetVisibility(false, true);
		LinkedMesh->SetHiddenInGame(true);
	}

	if (CollisionProxy && CollisionProxy != LinkedMesh)
	{
		CollisionProxy->SetSimulatePhysics(false);
		CollisionProxy->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		CollisionProxy->SetCollisionProfileName(TEXT("NoCollision"));
		CollisionProxy->SetVisibility(false, true);
		CollisionProxy->SetHiddenInGame(true);
	}

	if (SmokeNiagaraComponent)
	{
		SmokeNiagaraComponent->DeactivateImmediate();
		SmokeNiagaraComponent->SetActive(false, true);
	}

	// The Blueprint exhaust component is only a placement/asset reference once the assembly owns the exhaust.
	if (ExhaustPlacementComponent)
	{
		ExhaustPlacementComponent->DeactivateImmediate();
		ExhaustPlacementComponent->SetActive(false, true);
	}
}

void UThrusterComponent::CacheLinkedMeshTransform()
{
	if (!LinkedMesh || bInitialMeshRotCached)
	{
		return;
	}

	InitialLinkedMeshRelativeQuat = LinkedMesh->GetRelativeTransform().GetRotation();
	InitialLinkedMeshRelativeTransform = LinkedMesh->GetRelativeTransform();
	OriginalLinkedMeshParent = LinkedMesh->GetAttachParent();
	bInitialMeshRotCached = true;
}

void UThrusterComponent::SetGimbalPivotComponent(USceneComponent* InPivotComp)
{
	OptionalGimbalPivotComponent = InPivotComp;
	ResolveThrustCenterOffsetFromPivot();
}

void UThrusterComponent::SetThrustCenterComponent(USceneComponent* InCenterComp)
{
	OptionalThrustCenterComponent = InCenterComp;
	ResolveThrustCenterOffsetFromPivot();
}

void UThrusterComponent::SetLinkedMesh(UStaticMeshComponent* InMesh)
{
	if (LinkedMesh == InMesh)
	{
		return;
	}

	LinkedMesh = InMesh;
	bInitialMeshRotCached = false;
	CacheLinkedMeshTransform();
	ResolveThrustCenterOffsetFromPivot();

	if (bHasThrusterBegunPlay && bUseConstrainedAssemblyActor && GetOwner() && GetOwner()->HasAuthority())
	{
		SpawnOrSyncThrusterAssembly();
		if (UDroneMovementComponent* Movement = GetOwner()->FindComponentByClass<UDroneMovementComponent>())
		{
			Movement->RegisterThruster(this);
		}
	}
}

void UThrusterComponent::SetThrusterSmokeVfx(UNiagaraComponent* InNiagaraComp)
{
	SmokeNiagaraComponent = InNiagaraComp;
	if (GetOwner() && GetOwner()->HasAuthority())
	{
		UpdateSmokeVfxFromHealth();
	}
	else
	{
		ApplySmokeVfxActive(ReplicatedSmokeActive);
	}
}

void UThrusterComponent::SetThrusterVfx(UNiagaraComponent* InNiagaraComp)
{
	SetThrusterSmokeVfx(InNiagaraComp);
}

void UThrusterComponent::SetThrusterExhaustVfx(UNiagaraComponent* InNiagaraComp)
{
	ExhaustPlacementComponent = InNiagaraComp;
	if (ThrusterAssemblyActor && IsValid(ThrusterAssemblyActor))
	{
		ConfigureExhaustPresentation();
		if (ExhaustPlacementComponent)
		{
			ExhaustPlacementComponent->DeactivateImmediate();
			ExhaustPlacementComponent->SetActive(false, true);
		}
	}
}

FTransform UThrusterComponent::ComputeExhaustRelativeToPivot() const
{
	// GimbalVisualPivot on the assembly shares this component's pivot frame (thrust = local +Z).
	if (ExhaustPlacementComponent)
	{
		return ExhaustPlacementComponent->GetComponentTransform().GetRelativeTransform(GetGimbalPivotWorldTransform());
	}

	// Default: at the thrust center, local +Z flipped to point along the exhaust (opposite the thrust).
	const FQuat ExhaustQuat = FQuat(FRotator(180.f, 0.f, 0.f)) * FQuat(ExhaustRotationOffset);
	return FTransform(ExhaustQuat, ResolvedThrustCenterOffsetFromPivot + ExhaustLocalOffset, FVector::OneVector);
}

void UThrusterComponent::ConfigureExhaustPresentation()
{
	if (!ThrusterAssemblyActor || !IsValid(ThrusterAssemblyActor))
	{
		return;
	}

	UNiagaraSystem* Asset = (ExhaustPlacementComponent && ExhaustPlacementComponent->GetAsset())
		? ExhaustPlacementComponent->GetAsset()
		: ExhaustVfxAsset;
	ThrusterAssemblyActor->ConfigureExhaustPresentation(Asset, ComputeExhaustRelativeToPivot());
	SmoothedExhaustThrottle = 0.f;
}

void UThrusterComponent::SetVisualThrottle(float Throttle)
{
	VisualThrottle = FMath::IsFinite(Throttle) ? FMath::Clamp(Throttle, 0.f, 1.f) : 0.f;
	if (GetOwnerRole() == ROLE_Authority)
	{
		ReplicatedThrottle = static_cast<uint8>(FMath::Clamp(FMath::RoundToInt(VisualThrottle * 255.f), 0, 255));
	}
}

void UThrusterComponent::StopExhaustVfx()
{
	VisualThrottle = 0.f;
	SmoothedExhaustThrottle = 0.f;
	if (GetOwnerRole() == ROLE_Authority)
	{
		ReplicatedThrottle = 0;
	}

	if (ThrusterAssemblyActor && IsValid(ThrusterAssemblyActor))
	{
		ThrusterAssemblyActor->SetExhaustState(false, 0.f, NAME_None, 1.f, true);
	}
	else if (ExhaustPlacementComponent)
	{
		ExhaustPlacementComponent->DeactivateImmediate();
	}
}

void UThrusterComponent::UpdateExhaustVfx(float DeltaTime)
{
	if (GetNetMode() == NM_DedicatedServer)
	{
		return;
	}

	const bool bAuthority = (GetOwnerRole() == ROLE_Authority);
	const bool bCanThrust = !bIsDetached && IsOperational();
	const float TargetThrottle = bCanThrust
		? (bAuthority ? VisualThrottle : static_cast<float>(ReplicatedThrottle) / 255.f)
		: 0.f;

	SmoothedExhaustThrottle = (ExhaustThrottleSmoothingSpeed > 0.f)
		? FMath::FInterpTo(SmoothedExhaustThrottle, TargetThrottle, DeltaTime, ExhaustThrottleSmoothingSpeed)
		: TargetThrottle;

	// Stop as soon as the thruster is not being used; the smoothing only shapes the ramp while it is.
	const float MinThrottle = FMath::Clamp(ExhaustMinThrottle, 0.f, 0.99f);
	const bool bEmit = bCanThrust && TargetThrottle >= MinThrottle && SmoothedExhaustThrottle >= MinThrottle;

	const float Alpha = FMath::Clamp((SmoothedExhaustThrottle - MinThrottle) / FMath::Max(1.f - MinThrottle, KINDA_SMALL_NUMBER), 0.f, 1.f);
	const float LengthScale = bScaleExhaustWithThrottle ? FMath::Lerp(ExhaustLengthScaleMin, ExhaustLengthScaleMax, Alpha) : 1.f;

	if (ThrusterAssemblyActor && IsValid(ThrusterAssemblyActor))
	{
		ThrusterAssemblyActor->SetExhaustState(bEmit, SmoothedExhaustThrottle, ExhaustThrottleParameterName, LengthScale);
		return;
	}

	// Legacy (no assembly actor): drive the Blueprint component directly (no stretching, it has no base scale cache).
	if (ExhaustPlacementComponent && ExhaustPlacementComponent->GetAsset())
	{
		if (!bEmit)
		{
			if (ExhaustPlacementComponent->IsActive())
			{
				ExhaustPlacementComponent->Deactivate();
			}
			return;
		}
		if (!ExhaustPlacementComponent->IsActive())
		{
			ExhaustPlacementComponent->Activate(true);
		}
		if (!ExhaustThrottleParameterName.IsNone())
		{
			ExhaustPlacementComponent->SetVariableFloat(ExhaustThrottleParameterName, SmoothedExhaustThrottle);
		}
	}
}

void UThrusterComponent::TickComponent(float DeltaTime, ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	if (!bIsDetached)
	{
		const float SafeMaxYaw = FMath::Max(MaxGimbalAngle, KINDA_SMALL_NUMBER);
		const float DesiredYawDeg = TargetGimbalAlpha * MaxGimbalAngle;
		CurrentGimbalAngle = FMath::FInterpTo(CurrentGimbalAngle, DesiredYawDeg, DeltaTime, GimbalInterpSpeed / SafeMaxYaw);

		const float SafeMaxPitch = FMath::Max(MaxPitchGimbalAngle, KINDA_SMALL_NUMBER);
		const float DesiredPitchDeg = TargetPitchGimbalAlpha * MaxPitchGimbalAngle;
		CurrentPitchGimbalAngle = FMath::FInterpTo(CurrentPitchGimbalAngle, DesiredPitchDeg, DeltaTime, GimbalInterpSpeed / SafeMaxPitch);

		UpdateVisualGimbalPresentation();
	}

	UpdateExhaustVfx(DeltaTime);

	if (bDrawGimbalDebug && GetWorld())
	{
		const FTransform PivotWorld = GetGimbalPivotWorldTransform();
		const FVector ForceOrigin = GetThrustApplicationWorldLocation();
		const FVector ThrustDir = GetCurrentThrustVector();

		DrawDebugSphere(GetWorld(), PivotWorld.GetLocation(), 6.f, 8, FColor::Cyan, false, -1.f, 0, 1.5f);
		DrawDebugSphere(GetWorld(), ForceOrigin, 7.f, 8, FColor::Green, false, -1.f, 0, 1.5f);
		DrawDebugLine(GetWorld(), PivotWorld.GetLocation(), ForceOrigin, FColor::White, false, -1.f, 0, 1.0f);
		DrawDebugDirectionalArrow(GetWorld(), ForceOrigin, ForceOrigin + ThrustDir * 60.f, 10.f, FColor::Yellow, false, -1.f, 0, 2.0f);
	}
}

void UThrusterComponent::UpdateVisualGimbalPresentation()
{
	if (!bEnableVisualGimbalAnimation)
	{
		return;
	}

	const FQuat CombinedLocalQuat = GetCombinedLocalGimbalQuatForAnglesDeg(CurrentGimbalAngle, CurrentPitchGimbalAngle);

	if (ThrusterAssemblyActor && IsValid(ThrusterAssemblyActor))
	{
		ThrusterAssemblyActor->SetVisualGimbalRotation(CombinedLocalQuat);
		return;
	}

	// Legacy fallback only when constrained assembly actor is disabled.
	if (LinkedMesh && !bIsDetached && bInitialMeshRotCached)
	{
		const FQuat ComponentRelativeQuat = GetRelativeTransform().GetRotation();
		const FQuat ParentSpaceDelta = ComponentRelativeQuat * CombinedLocalQuat * ComponentRelativeQuat.Inverse();
		LinkedMesh->SetRelativeRotation(ParentSpaceDelta * InitialLinkedMeshRelativeQuat);
	}
}

FVector UThrusterComponent::GetSafeLocalGimbalAxis() const
{
	const FVector LocalUp = FVector::UpVector;
	FVector LocalAxis = GimbalAxis.GetSafeNormal();
	if (LocalAxis.IsNearlyZero() || FMath::Abs(FVector::DotProduct(LocalAxis, LocalUp)) > 0.95f)
	{
		const FVector Fallback = FVector::CrossProduct(LocalUp, FVector::ForwardVector).GetSafeNormal();
		LocalAxis = Fallback.IsNearlyZero() ? FVector::RightVector : Fallback;
	}
	return LocalAxis;
}

FVector UThrusterComponent::GetSafeLocalPitchGimbalAxis() const
{
	const FVector LocalUp = FVector::UpVector;
	const FVector YawAxis = GetSafeLocalGimbalAxis();
	FVector PitchAxis = GimbalAxisPitch.GetSafeNormal();
	if (PitchAxis.IsNearlyZero()
		|| FMath::Abs(FVector::DotProduct(PitchAxis, LocalUp)) > 0.95f
		|| FMath::Abs(FVector::DotProduct(PitchAxis, YawAxis)) > 0.90f)
	{
		const FVector Fallback = FVector::CrossProduct(LocalUp, YawAxis).GetSafeNormal();
		PitchAxis = Fallback.IsNearlyZero() ? FVector::RightVector : Fallback;
	}
	return PitchAxis;
}

FVector UThrusterComponent::GetSafeWorldGimbalAxis() const
{
	return GetGimbalPivotWorldTransform().TransformVectorNoScale(GetSafeLocalGimbalAxis()).GetSafeNormal();
}

FVector UThrusterComponent::GetSafeWorldPitchGimbalAxis() const
{
	return GetGimbalPivotWorldTransform().TransformVectorNoScale(GetSafeLocalPitchGimbalAxis()).GetSafeNormal();
}

FQuat UThrusterComponent::GetCombinedLocalGimbalQuatForAnglesDeg(float YawGimbalDeg, float PitchGimbalDeg) const
{
	const FQuat YawQuat(GetSafeLocalGimbalAxis(), FMath::DegreesToRadians(YawGimbalDeg));
	const FQuat PitchQuat(GetSafeLocalPitchGimbalAxis(), FMath::DegreesToRadians(PitchGimbalDeg));
	return PitchQuat * YawQuat;
}

FVector UThrusterComponent::GetThrustVectorForAnglesDeg(float YawGimbalDeg, float PitchGimbalDeg) const
{
	const FQuat CombinedLocalQuat = GetCombinedLocalGimbalQuatForAnglesDeg(YawGimbalDeg, PitchGimbalDeg);
	const FVector LocalDir = CombinedLocalQuat.RotateVector(FVector::UpVector);
	return GetGimbalPivotWorldTransform().TransformVectorNoScale(LocalDir).GetSafeNormal();
}

FVector UThrusterComponent::GetThrustVectorForAngleDeg(float GimbalAngleDeg) const
{
	return GetThrustVectorForAnglesDeg(GimbalAngleDeg, CurrentPitchGimbalAngle);
}

FVector UThrusterComponent::GetCurrentThrustVector() const
{
	return GetThrustVectorForAnglesDeg(CurrentGimbalAngle, CurrentPitchGimbalAngle);
}

FVector UThrusterComponent::GetThrustApplicationWorldLocationForAnglesDeg(float YawGimbalDeg, float PitchGimbalDeg) const
{
	const FTransform PivotWorld = GetGimbalPivotWorldTransform();
	if (ResolvedThrustCenterOffsetFromPivot.IsNearlyZero())
	{
		return PivotWorld.GetLocation();
	}
	const FQuat CombinedLocalQuat = GetCombinedLocalGimbalQuatForAnglesDeg(YawGimbalDeg, PitchGimbalDeg);
	const FVector RotatedOffsetFromPivot = CombinedLocalQuat.RotateVector(ResolvedThrustCenterOffsetFromPivot);
	return PivotWorld.TransformPositionNoScale(RotatedOffsetFromPivot);
}

FVector UThrusterComponent::GetThrustApplicationWorldLocation() const
{
	return GetThrustApplicationWorldLocationForAnglesDeg(CurrentGimbalAngle, CurrentPitchGimbalAngle);
}

void UThrusterComponent::SetGimbalTargets(float YawAlpha, float PitchAlpha)
{
	TargetGimbalAlpha = FMath::Clamp(YawAlpha, -1.f, 1.f);
	TargetPitchGimbalAlpha = FMath::Clamp(PitchAlpha, -1.f, 1.f);

	if (GetOwnerRole() == ROLE_Authority)
	{
		ReplicatedGimbalTarget = static_cast<uint8>(FMath::Clamp(FMath::RoundToInt((TargetGimbalAlpha + 1.f) * 127.5f), 0, 255));
		ReplicatedPitchGimbalTarget = static_cast<uint8>(FMath::Clamp(FMath::RoundToInt((TargetPitchGimbalAlpha + 1.f) * 127.5f), 0, 255));
	}
}

void UThrusterComponent::SetGimbalTarget(float TargetAlpha)
{
	SetGimbalTargets(TargetAlpha, TargetPitchGimbalAlpha);
}

void UThrusterComponent::SetPitchGimbalTarget(float PitchAlpha)
{
	SetGimbalTargets(TargetGimbalAlpha, PitchAlpha);
}

void UThrusterComponent::SyncGimbalAnglesFromAlphas(float AppliedYawAlpha, float AppliedPitchAlpha)
{
	TargetGimbalAlpha = FMath::Clamp(AppliedYawAlpha, -1.f, 1.f);
	TargetPitchGimbalAlpha = FMath::Clamp(AppliedPitchAlpha, -1.f, 1.f);
	CurrentGimbalAngle = TargetGimbalAlpha * MaxGimbalAngle;
	CurrentPitchGimbalAngle = TargetPitchGimbalAlpha * MaxPitchGimbalAngle;

	if (GetOwnerRole() == ROLE_Authority)
	{
		ReplicatedGimbalTarget = static_cast<uint8>(FMath::Clamp(FMath::RoundToInt((TargetGimbalAlpha + 1.f) * 127.5f), 0, 255));
		ReplicatedPitchGimbalTarget = static_cast<uint8>(FMath::Clamp(FMath::RoundToInt((TargetPitchGimbalAlpha + 1.f) * 127.5f), 0, 255));
	}

	if (!bIsDetached)
	{
		UpdateVisualGimbalPresentation();
	}
}

void UThrusterComponent::SyncGimbalAngleFromAlpha(float AppliedAlpha)
{
	SyncGimbalAnglesFromAlphas(AppliedAlpha, TargetPitchGimbalAlpha);
}

float UThrusterComponent::GetEffectiveThrustAuthorityNormalized() const
{
	if (!IsOperational())
	{
		return 0.f;
	}
	if (!bScaleMaxThrustWithHealth)
	{
		return 1.f;
	}
	const float MinFrac = FMath::Clamp(MinDegradedThrustFraction, 0.f, 1.f);
	return FMath::Lerp(MinFrac, 1.f, FMath::Clamp(CurrentHealth, 0.f, 1.f));
}

float UThrusterComponent::GetAppliedThrust(float Throttle) const
{
	if (!IsOperational())
	{
		return 0.f;
	}
	return FMath::Clamp(Throttle, -1.f, 1.f) * MaxThrust * GetEffectiveThrustAuthorityNormalized();
}

bool UThrusterComponent::OwnsHitComponent(UPrimitiveComponent* HitComp) const
{
	if (!HitComp)
	{
		return false;
	}
	if (ThrusterAssemblyActor && ThrusterAssemblyActor->ThrusterPhysicsBody == HitComp)
	{
		return true;
	}
	return (LinkedMesh && LinkedMesh == HitComp)
		|| (CollisionProxy && CollisionProxy == HitComp);
}

void UThrusterComponent::ApplyNormalizedDamage(float NormalizedAmount, FVector ImpulseDir, float RawDamage, FVector HitLocation)
{
	if (bIsDetached)
	{
		return;
	}

	UPrimitiveComponent* HullBody = CachedHullBody ? CachedHullBody : ResolveAuthoritativeHullBody();
	if (HullBody && HullBody->IsSimulatingPhysics())
	{
		HullBody->AddImpulseAtLocation(ImpulseDir * DamageImpulseStrength, HitLocation);
	}

	if (GetOwnerRole() == ROLE_Authority)
	{
		const float DamageToApply = (RawDamage > 0.f) ? RawDamage : (FMath::Max(0.f, NormalizedAmount) * MaxHealth);
		TakeThrusterDamage(DamageToApply);
	}
}

void UThrusterComponent::TakeThrusterDamage(float Damage)
{
	if (bIsDetached || Damage <= 0.f)
	{
		return;
	}

	const float PreHealth = Health;
	Health = FMath::Clamp(Health - Damage, 0.f, FMath::Max(MaxHealth, KINDA_SMALL_NUMBER));

	if (Health <= 0.f)
	{
		DetachAndFallFromPreHealth(PreHealth);
		return;
	}

	RefreshNormalizedHealth();
}

void UThrusterComponent::DetachAndFall()
{
	DetachAndFallFromPreHealth(Health);
}

void UThrusterComponent::FailThruster()
{
	if (GetOwnerRole() < ROLE_Authority || bIsDetached)
	{
		return;
	}

	bIsDetached = true;
	Health = 0.f;
	RefreshNormalizedHealth();
}

void UThrusterComponent::DetachAndFallFromPreHealth(float PreDetachHealthForSmokeLatch)
{
	if (GetOwnerRole() < ROLE_Authority || bIsDetached)
	{
		return;
	}

	const float HalfHp = MaxHealth * 0.5f;
	const bool bKeepSmokeOnDebris =
		ReplicatedSmokeActive
		|| (PreDetachHealthForSmokeLatch > KINDA_SMALL_NUMBER
			&& PreDetachHealthForSmokeLatch <= HalfHp + KINDA_SMALL_NUMBER);

	bIsDetached = true;
	Health = 0.f;
	ReplicatedSmokeActive = bKeepSmokeOnDebris;
	StopExhaustVfx();

	RefreshNormalizedHealth();

	if (ThrusterAssemblyActor && IsValid(ThrusterAssemblyActor))
	{
		UPrimitiveComponent* HullBody = CachedHullBody ? CachedHullBody : ResolveAuthoritativeHullBody();
		FVector PointVelocity = GetOwner() ? GetOwner()->GetVelocity() : FVector::ZeroVector;
		if (HullBody)
		{
			const FVector HullVel = HullBody->GetPhysicsLinearVelocity();
			const FVector HullOmegaRad = FMath::DegreesToRadians(HullBody->GetPhysicsAngularVelocityInDegrees());
			const FVector HullCOM = HullBody->GetCenterOfMass();
			const FVector AssemblyCOM = ThrusterAssemblyActor->ThrusterPhysicsBody
				? ThrusterAssemblyActor->ThrusterPhysicsBody->GetCenterOfMass()
				: ThrusterAssemblyActor->GetActorLocation();
			const FVector RadiusFromCOM = AssemblyCOM - HullCOM;
			PointVelocity = HullVel + FVector::CrossProduct(HullOmegaRad, RadiusFromCOM);
		}

		const FVector AwayFromDrone = (ThrusterAssemblyActor->GetActorLocation() - (GetOwner() ? GetOwner()->GetActorLocation() : FVector::ZeroVector)).GetSafeNormal();
		const FVector ExtraImpulse = AwayFromDrone * DetachExtraImpulseStrength;
		const FVector RandomSpinDeg(FMath::RandRange(-35.f, 35.f), FMath::RandRange(-35.f, 35.f), FMath::RandRange(-20.f, 20.f));

		ThrusterAssemblyActor->ReleaseConstraintAndDetach(PointVelocity, ExtraImpulse, RandomSpinDeg);
		ThrusterAssemblyActor->SetSmokeActive(ReplicatedSmokeActive);
	}
	else if (LinkedMesh)
	{
		const FVector ParentVelocity = GetOwner() ? GetOwner()->GetVelocity() : FVector::ZeroVector;
		LinkedMesh->DetachFromComponent(FDetachmentTransformRules::KeepWorldTransform);
		LinkedMesh->SetSimulatePhysics(true);
		if (!bLockCollisionSettings)
		{
			LinkedMesh->SetCollisionProfileName(TEXT("PhysicsActor"));
		}
		LinkedMesh->SetPhysicsLinearVelocity(ParentVelocity);
		LinkedMesh->AddAngularImpulseInDegrees(
			FVector(FMath::RandRange(-20, 20), FMath::RandRange(-20, 20), 10.f),
			NAME_None,
			true);
	}

	ApplySmokeVfxActive(ReplicatedSmokeActive);
}

void UThrusterComponent::OnRep_bIsDetached()
{
	if (!bIsDetached)
	{
		return;
	}

	if (CollisionProxy)
	{
		CollisionProxy->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		CollisionProxy->SetVisibility(false);
	}

	if (ThrusterAssemblyActor && IsValid(ThrusterAssemblyActor))
	{
		ThrusterAssemblyActor->SetSmokeActive(ReplicatedSmokeActive);
	}
	else
	{
		ApplySmokeVfxActive(ReplicatedSmokeActive);
	}
}

void UThrusterComponent::OnRep_ThrusterAssemblyActor()
{
    if (!ThrusterAssemblyActor || !IsValid(ThrusterAssemblyActor))
    {
        return;
    }

    ConfigureAssemblyPresentation();

    DisableLegacyPawnComponentsForAssembly();

    UpdateVisualGimbalPresentation();

    ThrusterAssemblyActor->SetSmokeActive(ReplicatedSmokeActive);
}

void UThrusterComponent::OnRep_ReplicatedGimbalTarget()
{
	TargetGimbalAlpha = (static_cast<float>(ReplicatedGimbalTarget) / 127.5f) - 1.f;
}

void UThrusterComponent::OnRep_ReplicatedPitchGimbalTarget()
{
	TargetPitchGimbalAlpha = (static_cast<float>(ReplicatedPitchGimbalTarget) / 127.5f) - 1.f;
}

void UThrusterComponent::OnRep_ReplicatedSmokeActive()
{
	ApplySmokeVfxActive(ReplicatedSmokeActive);
}

void UThrusterComponent::ResetForTraining()
{
	bIsDetached = false;
	TargetGimbalAlpha = 0.0f;
	CurrentGimbalAngle = 0.0f;
	TargetPitchGimbalAlpha = 0.0f;
	CurrentPitchGimbalAngle = 0.0f;
	ReplicatedGimbalTarget = 127;
	ReplicatedPitchGimbalTarget = 127;
	ReplicatedSmokeActive = false;

	Health = MaxHealth;
	RefreshNormalizedHealth();

	UPrimitiveComponent* HullBody = CachedHullBody ? CachedHullBody : ResolveAuthoritativeHullBody();

	if (bUseConstrainedAssemblyActor && GetOwner() && GetOwner()->HasAuthority())
	{
		ResolveThrustCenterOffsetFromPivot();
		if (!ThrusterAssemblyActor || !IsValid(ThrusterAssemblyActor))
		{
			SpawnOrSyncThrusterAssembly();
		}
		else
		{
			ThrusterAssemblyActor->SetCollisionOptions(bAssemblyNoCollision, bAssemblyNoCollision && bAssemblyNoCollisionWhenDetached);
			ThrusterAssemblyActor->ResetAssemblyToMount(HullBody, GetAssemblyBodyWorldTransform(), AssemblyMassKg, AssemblyCollisionExtentCm);
		}
		DisableLegacyPawnComponentsForAssembly();
	}
	else
	{
		if (LinkedMesh)
		{
			LinkedMesh->SetSimulatePhysics(false);
			if (!bLockCollisionSettings)
			{
				LinkedMesh->SetCollisionProfileName(TEXT("NoCollision"));
			}
			LinkedMesh->SetHiddenInGame(false);
			LinkedMesh->SetVisibility(true);

			if (!LinkedMesh->GetAttachParent())
			{
				USceneComponent* ReattachTarget = OriginalLinkedMeshParent;
				if (!ReattachTarget && GetOwner())
				{
					ReattachTarget = GetOwner()->GetRootComponent();
				}
				if (ReattachTarget)
				{
					LinkedMesh->AttachToComponent(
						ReattachTarget,
						FAttachmentTransformRules::SnapToTargetNotIncludingScale);
				}
			}

			if (bInitialMeshRotCached)
			{
				LinkedMesh->SetRelativeTransform(InitialLinkedMeshRelativeTransform);
			}
		}

		if (CollisionProxy && CollisionProxy != LinkedMesh)
		{
			if (!bLockCollisionSettings)
			{
				CollisionProxy->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
			}
			CollisionProxy->SetVisibility(false);
		}
	}

	UpdateVisualGimbalPresentation();
	SetVisibility(true, false);
	SetActive(true);
	SetComponentTickEnabled(true);
}

void UThrusterComponent::RefreshNormalizedHealth()
{
	const float SafeMaxHealth = FMath::Max(MaxHealth, KINDA_SMALL_NUMBER);
	CurrentHealth = FMath::Clamp(Health / SafeMaxHealth, 0.f, 1.f);
	if (GetOwner() && GetOwner()->HasAuthority())
	{
		UpdateSmokeVfxFromHealth();
	}
}

void UThrusterComponent::UpdateSmokeVfxFromHealth()
{
	if (GetOwnerRole() != ROLE_Authority)
	{
		return;
	}

	const float HalfHp = MaxHealth * 0.5f;
	bool bWantSmoke = false;

	if (!bIsDetached)
	{
		bWantSmoke = Health > KINDA_SMALL_NUMBER && Health <= HalfHp + KINDA_SMALL_NUMBER;
	}
	else
	{
		bWantSmoke = ReplicatedSmokeActive;
	}

	ReplicatedSmokeActive = bWantSmoke;
	ApplySmokeVfxActive(bWantSmoke);
}

void UThrusterComponent::ApplySmokeVfxActive(bool bEnable)
{
	if (ThrusterAssemblyActor && IsValid(ThrusterAssemblyActor))
	{
		ThrusterAssemblyActor->SetSmokeActive(bEnable);
	}

	if (!SmokeNiagaraComponent)
	{
		return;
	}

	if (bUseConstrainedAssemblyActor && ThrusterAssemblyActor)
	{
		SmokeNiagaraComponent->DeactivateImmediate();
		SmokeNiagaraComponent->SetActive(false, true);
		return;
	}

	if (!bEnable)
	{
		SmokeNiagaraComponent->DeactivateImmediate();
		SmokeNiagaraComponent->SetActive(false, true);
		return;
	}

	SmokeNiagaraComponent->SetActive(true, true);
}
