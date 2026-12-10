#include "DroneThrusterAssembly.h"
#include "ThrusterComponent.h"
#include "DronePawn.h"
#include "Components/BoxComponent.h"
#include "Components/StaticMeshComponent.h"
#include "PhysicsEngine/PhysicsConstraintComponent.h"
#include "PhysicsEngine/BodyInstance.h"
#include "NiagaraComponent.h"
#include "NiagaraSystem.h"
#include "Engine/DamageEvents.h"
#include "Net/UnrealNetwork.h"

ADroneThrusterAssembly::ADroneThrusterAssembly()
{
	PrimaryActorTick.bCanEverTick = false;
	bReplicates = true;
	SetReplicateMovement(true);

	bAlwaysRelevant = false;
	bNetUseOwnerRelevancy = true;

	NetUpdateFrequency = 30.f;
	MinNetUpdateFrequency = 15.f;
	bAlwaysRelevant = false;

	ThrusterPhysicsBody = CreateDefaultSubobject<UBoxComponent>(TEXT("ThrusterPhysicsBody"));
	ThrusterPhysicsBody->InitBoxExtent(ConfiguredExtentCm);
	ThrusterPhysicsBody->SetCollisionProfileName(TEXT("PhysicsActor"));
	ThrusterPhysicsBody->SetCollisionEnabled(ECollisionEnabled::QueryAndPhysics);
	ThrusterPhysicsBody->SetNotifyRigidBodyCollision(true);
	ThrusterPhysicsBody->SetSimulatePhysics(false);
	ThrusterPhysicsBody->SetHiddenInGame(true);
	RootComponent = ThrusterPhysicsBody;

	FixedConstraint = CreateDefaultSubobject<UPhysicsConstraintComponent>(TEXT("FixedConstraint"));
	FixedConstraint->SetupAttachment(ThrusterPhysicsBody);
	FixedConstraint->SetDisableCollision(true);

	GimbalVisualPivot = CreateDefaultSubobject<USceneComponent>(TEXT("GimbalVisualPivot"));
	GimbalVisualPivot->SetupAttachment(ThrusterPhysicsBody);
	GimbalVisualPivot->SetMobility(EComponentMobility::Movable);

	WholeThrusterVisual = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("WholeThrusterVisual"));
	WholeThrusterVisual->SetupAttachment(GimbalVisualPivot);
	WholeThrusterVisual->SetCollisionEnabled(ECollisionEnabled::NoCollision);
	WholeThrusterVisual->SetCollisionProfileName(TEXT("NoCollision"));
	WholeThrusterVisual->SetSimulatePhysics(false);
	WholeThrusterVisual->SetGenerateOverlapEvents(false);

	SmokeVfxComponent = CreateDefaultSubobject<UNiagaraComponent>(TEXT("SmokeVfx"));
	SmokeVfxComponent->SetupAttachment(WholeThrusterVisual);
	SmokeVfxComponent->bAutoActivate = false;

	ExhaustVfxComponent = CreateDefaultSubobject<UNiagaraComponent>(TEXT("ExhaustVfx"));
	ExhaustVfxComponent->SetupAttachment(GimbalVisualPivot);
	ExhaustVfxComponent->bAutoActivate = false;
}

void ADroneThrusterAssembly::ConfigureExhaustPresentation(UNiagaraSystem* ExhaustAsset, const FTransform& ExhaustRelativeToPivot)
{
	if (!ExhaustVfxComponent)
	{
		return;
	}

	bHasExhaustAsset = (ExhaustAsset != nullptr);
	ExhaustVfxComponent->DeactivateImmediate();
	if (ExhaustAsset)
	{
		ExhaustVfxComponent->SetAsset(ExhaustAsset);
	}
	ExhaustBaseScale = ExhaustRelativeToPivot.GetScale3D();
	ExhaustVfxComponent->SetRelativeTransform(ExhaustRelativeToPivot);
}

void ADroneThrusterAssembly::SetExhaustState(bool bEmit, float Throttle, FName ParamName, float LengthScale, bool bImmediate)
{
	if (!ExhaustVfxComponent || !bHasExhaustAsset)
	{
		return;
	}

	if (!bEmit)
	{
		if (bImmediate)
		{
			ExhaustVfxComponent->DeactivateImmediate();
		}
		else if (ExhaustVfxComponent->IsActive())
		{
			ExhaustVfxComponent->Deactivate(); // Stop spawning; live particles finish naturally.
		}
		return;
	}

	if (!ExhaustVfxComponent->IsActive())
	{
		ExhaustVfxComponent->Activate(true);
	}
	if (!ParamName.IsNone())
	{
		ExhaustVfxComponent->SetVariableFloat(ParamName, FMath::Clamp(Throttle, 0.f, 1.f));
	}
	ExhaustVfxComponent->SetRelativeScale3D(FVector(ExhaustBaseScale.X, ExhaustBaseScale.Y, ExhaustBaseScale.Z * LengthScale));
}

void ADroneThrusterAssembly::GetLifetimeReplicatedProps(TArray<FLifetimeProperty>& OutLifetimeProps) const
{
	Super::GetLifetimeReplicatedProps(OutLifetimeProps);
	DOREPLIFETIME(ADroneThrusterAssembly, bAssemblyDetached);
	DOREPLIFETIME(ADroneThrusterAssembly, SlotId);
	DOREPLIFETIME(ADroneThrusterAssembly, bNoCollisionWhileAttached);
	DOREPLIFETIME(ADroneThrusterAssembly, bNoCollisionWhenDetached);
}

void ADroneThrusterAssembly::ConfigureVisualPresentation(
	UStaticMesh* VisualMesh,
	const TArray<UMaterialInterface*>& Materials,
	const FVector& PivotOffsetInAssemblyBody,
	const FTransform& VisualRelativeToPivot,
	UNiagaraSystem* SmokeAsset,
	const FTransform& SmokeRelativeTransform)
{
	if (GimbalVisualPivot)
	{
		GimbalVisualPivot->SetRelativeLocation(PivotOffsetInAssemblyBody);
		GimbalVisualPivot->SetRelativeRotation(FQuat::Identity);
	}

	if (WholeThrusterVisual)
	{
		if (VisualMesh)
		{
			WholeThrusterVisual->SetStaticMesh(VisualMesh);
		}
		for (int32 MatIdx = 0; MatIdx < Materials.Num(); ++MatIdx)
		{
			if (Materials[MatIdx])
			{
				WholeThrusterVisual->SetMaterial(MatIdx, Materials[MatIdx]);
			}
		}
		AuthoredVisualRelativeTransform = VisualRelativeToPivot;
		WholeThrusterVisual->SetRelativeTransform(AuthoredVisualRelativeTransform);
		WholeThrusterVisual->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		WholeThrusterVisual->SetCollisionProfileName(TEXT("NoCollision"));
		WholeThrusterVisual->SetSimulatePhysics(false);
		WholeThrusterVisual->SetVisibility(true, true);
		WholeThrusterVisual->SetHiddenInGame(false);
	}

	if (SmokeVfxComponent)
	{
		if (SmokeAsset)
		{
			SmokeVfxComponent->SetAsset(SmokeAsset);
		}
		SmokeVfxComponent->SetRelativeTransform(SmokeRelativeTransform);
		SmokeVfxComponent->DeactivateImmediate();
	}
}

void ADroneThrusterAssembly::AttachAndConstrainToHull(
	UPrimitiveComponent* HullBody,
	UThrusterComponent* InOwnerThruster,
	EDroneThrusterSlot InSlotId,
	const FTransform& MountWorldTransform,
	float MassKg,
	const FVector& CollisionExtentCm)
{
	OwnerThruster = InOwnerThruster;
	ConstrainedHullBody = HullBody;
	SlotId = InSlotId;
	SetOwner(InOwnerThruster ? InOwnerThruster->GetOwner() : nullptr);

	ResetAssemblyToMount(HullBody, MountWorldTransform, MassKg, CollisionExtentCm);
}

void ADroneThrusterAssembly::ResetAssemblyToMount(
	UPrimitiveComponent* HullBody,
	const FTransform& MountWorldTransform,
	float MassKg,
	const FVector& CollisionExtentCm)
{
	if (!HasAuthority() || !ThrusterPhysicsBody)
	{
		return;
	}

	ConstrainedHullBody = HullBody;
	ConfiguredMassKg = FMath::Max(MassKg, 0.05f);
	ConfiguredExtentCm = FVector(
		FMath::Max(CollisionExtentCm.X, 2.f),
		FMath::Max(CollisionExtentCm.Y, 2.f),
		FMath::Max(CollisionExtentCm.Z, 2.f));

	// Sequence explicitly to avoid Chaos solver spikes:
	// 1) Break any existing constraint and stop simulation before teleporting.
	if (FixedConstraint)
	{
		FixedConstraint->BreakConstraint();
		FixedConstraint->TermComponentConstraint();
	}

	ThrusterPhysicsBody->SetSimulatePhysics(false);
	ThrusterPhysicsBody->SetPhysicsLinearVelocity(FVector::ZeroVector);
	ThrusterPhysicsBody->SetPhysicsAngularVelocityInDegrees(FVector::ZeroVector);
	ThrusterPhysicsBody->SetBoxExtent(ConfiguredExtentCm, true);

	bAssemblyDetached = false;
	ApplyAttachedCollisionState();

	// 2) Teleport to exact authored mount transform in world space.
	SetActorLocationAndRotation(
		MountWorldTransform.GetLocation(),
		MountWorldTransform.GetRotation().Rotator(),
		false,
		nullptr,
		ETeleportType::TeleportPhysics);

	// 3) Reset visual pivot and mesh to authored zero-gimbal pose.
	if (GimbalVisualPivot)
	{
		GimbalVisualPivot->SetRelativeRotation(FQuat::Identity);
	}
	if (WholeThrusterVisual)
	{
		WholeThrusterVisual->SetRelativeTransform(AuthoredVisualRelativeTransform);
		WholeThrusterVisual->SetVisibility(true, true);
		WholeThrusterVisual->SetHiddenInGame(false);
	}
	SetSmokeActive(false);

	// 4) Configure explicit mass and wake policy, enable simulation, then recreate fixed constraint.
	ThrusterPhysicsBody->SetMassOverrideInKg(NAME_None, ConfiguredMassKg, true);
	if (FBodyInstance* BI = ThrusterPhysicsBody->GetBodyInstance())
	{
		BI->bStartAwake = true;
		BI->SleepFamily = ESleepFamily::Custom;
		BI->CustomSleepThresholdMultiplier = 0.f;
	}

	if (HullBody && HullBody->IsSimulatingPhysics())
	{
		ThrusterPhysicsBody->SetSimulatePhysics(true);
		ThrusterPhysicsBody->WakeRigidBody();
		ConfigureConstraintSettings(HullBody);
	}
}

void ADroneThrusterAssembly::ReleaseConstraintAndDetach(
	const FVector& InheritedPointVelocity,
	const FVector& ExtraDetachLinearImpulse,
	const FVector& ExtraDetachAngularImpulseDeg)
{
	if (!HasAuthority() || bAssemblyDetached)
	{
		return;
	}

	bAssemblyDetached = true;
	SetExhaustState(false, 0.f, NAME_None, 1.f, true);

	// Break fixed constraint exactly once so the assembly becomes an independent rigid body.
	if (FixedConstraint)
	{
		FixedConstraint->BreakConstraint();
		FixedConstraint->TermComponentConstraint();
	}

	DetachFromActor(FDetachmentTransformRules::KeepWorldTransform);
	ApplyDetachedDebrisCollisionState();

	if (ThrusterPhysicsBody)
	{
		// Restore normal sleep family for falling debris so resting debris can sleep naturally.
		if (FBodyInstance* BI = ThrusterPhysicsBody->GetBodyInstance())
		{
			BI->SleepFamily = ESleepFamily::Normal;
			BI->CustomSleepThresholdMultiplier = 1.0f;
		}
		ThrusterPhysicsBody->SetMassOverrideInKg(NAME_None, ConfiguredMassKg, true);
		ThrusterPhysicsBody->SetSimulatePhysics(true);
		ThrusterPhysicsBody->WakeRigidBody();
		ThrusterPhysicsBody->SetPhysicsLinearVelocity(InheritedPointVelocity);
		if (!ExtraDetachLinearImpulse.IsNearlyZero())
		{
			ThrusterPhysicsBody->AddImpulse(ExtraDetachLinearImpulse, NAME_None, true);
		}
		if (!ExtraDetachAngularImpulseDeg.IsNearlyZero())
		{
			ThrusterPhysicsBody->AddAngularImpulseInDegrees(ExtraDetachAngularImpulseDeg, NAME_None, true);
		}
	}

	ForceNetUpdate();
}

void ADroneThrusterAssembly::OnRep_AssemblyDetached()
{
    if (HasAuthority())
    {
        return;
    }

    if (bAssemblyDetached)
    {
        SetExhaustState(false, 0.f, NAME_None, 1.f, true);
    }

    // The server simulates the detached rigid body.
    // Clients receive its replicated movement.
    if (ThrusterPhysicsBody)
    {
        ThrusterPhysicsBody->SetSimulatePhysics(false);
    }

    if (bAssemblyDetached)
    {
        ApplyDetachedDebrisCollisionState();
    }
    else
    {
        ApplyAttachedCollisionState();
    }
}

void ADroneThrusterAssembly::ConfigureConstraintSettings(UPrimitiveComponent* HullBody)
{
	if (!FixedConstraint || !HullBody || !ThrusterPhysicsBody)
	{
		return;
	}

	FixedConstraint->ConstraintInstance.SetDisableCollision(true);
	FixedConstraint->SetLinearXLimit(ELinearConstraintMotion::LCM_Locked, 0.f);
	FixedConstraint->SetLinearYLimit(ELinearConstraintMotion::LCM_Locked, 0.f);
	FixedConstraint->SetLinearZLimit(ELinearConstraintMotion::LCM_Locked, 0.f);
	FixedConstraint->SetAngularSwing1Limit(EAngularConstraintMotion::ACM_Locked, 0.f);
	FixedConstraint->SetAngularSwing2Limit(EAngularConstraintMotion::ACM_Locked, 0.f);
	FixedConstraint->SetAngularTwistLimit(EAngularConstraintMotion::ACM_Locked, 0.f);

	FixedConstraint->ConstraintInstance.ProfileInstance.bEnableProjection = true;
	FixedConstraint->ConstraintInstance.ProfileInstance.ProjectionLinearTolerance = 0.5f;
	FixedConstraint->ConstraintInstance.ProfileInstance.ProjectionAngularTolerance = 1.0f;
	FixedConstraint->ConstraintInstance.ProfileInstance.bLinearBreakable = false;
	FixedConstraint->ConstraintInstance.ProfileInstance.bAngularBreakable = false;

	FixedConstraint->SetConstrainedComponents(HullBody, NAME_None, ThrusterPhysicsBody, NAME_None);
}

void ADroneThrusterAssembly::SetCollisionOptions(bool bInNoCollisionWhileAttached, bool bInNoCollisionWhenDetached)
{
    bNoCollisionWhileAttached = bInNoCollisionWhileAttached;
    bNoCollisionWhenDetached = bInNoCollisionWhenDetached;

    if (bAssemblyDetached)
    {
        ApplyDetachedDebrisCollisionState();
    }
    else
    {
        ApplyAttachedCollisionState();
    }
}

void ADroneThrusterAssembly::ApplyIgnoreAllCollisionState()
{
    if (!ThrusterPhysicsBody)
    {
        return;
    }

    // NOT the "NoCollision" profile / ECollisionEnabled::NoCollision: a body without physics collision cannot
    // simulate, which would break the fixed constraint and drop the assembly's mass from the drone.
    ThrusterPhysicsBody->SetCollisionProfileName(TEXT("PhysicsActor"));
    ThrusterPhysicsBody->SetCollisionEnabled(
        HasAuthority()
            ? ECollisionEnabled::PhysicsOnly
            : ECollisionEnabled::NoCollision);
    ThrusterPhysicsBody->SetCollisionResponseToAllChannels(ECR_Ignore);
}

void ADroneThrusterAssembly::ApplyAttachedCollisionState()
{
    if (!ThrusterPhysicsBody)
    {
        return;
    }

    if (bNoCollisionWhileAttached)
    {
        ApplyIgnoreAllCollisionState();
        return;
    }

    ThrusterPhysicsBody->SetCollisionProfileName(TEXT("PhysicsActor"));

    ThrusterPhysicsBody->SetCollisionEnabled(
        HasAuthority()
            ? ECollisionEnabled::QueryAndPhysics
            : ECollisionEnabled::QueryOnly
    );

    if (AActor* DroneOwner = GetOwner())
    {
        ThrusterPhysicsBody->IgnoreActorWhenMoving(DroneOwner, true);
    }
}

void ADroneThrusterAssembly::ApplyDetachedDebrisCollisionState()
{
	if (!ThrusterPhysicsBody)
    {
        return;
    }

    if (bNoCollisionWhenDetached)
    {
        ApplyIgnoreAllCollisionState(); // debris will fall through the world
        return;
    }

    ThrusterPhysicsBody->SetCollisionProfileName(TEXT("PhysicsActor"));

    // Server owns physical simulation.
    // Clients retain collision queries for character movement and traces.
    ThrusterPhysicsBody->SetCollisionEnabled(
        HasAuthority()
            ? ECollisionEnabled::QueryAndPhysics
            : ECollisionEnabled::QueryOnly
    );

    // Explicitly guarantee world collision.
    ThrusterPhysicsBody->SetCollisionResponseToChannel(
        ECC_WorldStatic, ECR_Block);

    ThrusterPhysicsBody->SetCollisionResponseToChannel(
        ECC_WorldDynamic, ECR_Block);

    // Detached debris must physically obstruct players.
    ThrusterPhysicsBody->SetCollisionResponseToChannel(
        ECC_Pawn, ECR_Block);

    // It is no longer constrained to the drone.
    if (AActor* DroneOwner = GetOwner())
    {
        ThrusterPhysicsBody->IgnoreActorWhenMoving(DroneOwner, false);
    }
}

void ADroneThrusterAssembly::SetVisualGimbalRotation(const FQuat& PivotRelativeQuat)
{
	if (GimbalVisualPivot)
	{
		GimbalVisualPivot->SetRelativeRotation(PivotRelativeQuat);
	}
}

void ADroneThrusterAssembly::SetSmokeActive(bool bEnable)
{
	if (!SmokeVfxComponent)
	{
		return;
	}

	if (!bEnable)
	{
		SmokeVfxComponent->DeactivateImmediate();
		SmokeVfxComponent->SetActive(false, true);
		return;
	}

	SmokeVfxComponent->SetActive(true, true);
}

float ADroneThrusterAssembly::TakeDamage(
	float DamageAmount,
	FDamageEvent const& DamageEvent,
	AController* EventInstigator,
	AActor* DamageCauser)
{
	if (!HasAuthority())
	{
		return 0.f;
	}

	const float ActualDamage = Super::TakeDamage(DamageAmount, DamageEvent, EventInstigator, DamageCauser);
	if (ActualDamage <= 0.f || bAssemblyDetached)
	{
		return ActualDamage;
	}

	UThrusterComponent* Thr = OwnerThruster.Get();
	if (!Thr)
	{
		return ActualDamage;
	}

	if (DamageEvent.IsOfType(FPointDamageEvent::ClassID))
	{
		const FPointDamageEvent* PointDamage = static_cast<const FPointDamageEvent*>(&DamageEvent);
		Thr->ApplyNormalizedDamage(0.f, PointDamage->ShotDirection, ActualDamage, PointDamage->HitInfo.ImpactPoint);
	}
	else
	{
		Thr->TakeThrusterDamage(ActualDamage);
	}

	return ActualDamage;
}
