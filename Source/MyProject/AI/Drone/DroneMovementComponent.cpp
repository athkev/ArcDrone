#include "DroneMovementComponent.h"
#include "DronePawn.h"
#include "DroneThrusterAssembly.h"
#include "Components/BoxComponent.h"
#include "Engine/World.h"
#include "GameFramework/Pawn.h"
#include "PhysicsEngine/BodyInstance.h"
#include "DrawDebugHelpers.h"

UDroneMovementComponent::UDroneMovementComponent()
{
	PrimaryComponentTick.bCanEverTick = true;
	PrimaryComponentTick.bStartWithTickEnabled = true;
	PrimaryComponentTick.TickGroup = TG_PrePhysics;
	InitFixedSlotArray();
}

void UDroneMovementComponent::InitFixedSlotArray()
{
	if (ThrusterStates.Num() == DroneSchemaConstants::NumThrusterSlots)
	{
		return;
	}

	ThrusterStates.SetNum(DroneSchemaConstants::NumThrusterSlots);
	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		ThrusterStates[i] = FDroneThrusterState();
		ThrusterStates[i].SlotId = FDroneControlContract::IndexToSlot(i);
		ThrusterStates[i].YawSign = 1.f;
		ThrusterStates[i].PitchSign = 1.f;
	}
}

UPrimitiveComponent* UDroneMovementComponent::ResolvePhysicsBody() const
{
	if (const ADronePawn* DronePawn = Cast<ADronePawn>(GetOwner()))
	{
		return DronePawn->GetPhysicsBody();
	}
	return GetOwner() ? Cast<UPrimitiveComponent>(GetOwner()->GetRootComponent()) : nullptr;
}

void UDroneMovementComponent::BeginPlay()
{
	Super::BeginPlay();

	InitFixedSlotArray();
	RootPrim = ResolvePhysicsBody();

	if (RootPrim)
	{
		if (FBodyInstance* BI = RootPrim->GetBodyInstance())
		{
			BI->bStartAwake = true;
			BI->SleepFamily = ESleepFamily::Custom;
			BI->CustomSleepThresholdMultiplier = 0.f;
		}
	}

	ValidateAndBuildSlotTable();
}

bool UDroneMovementComponent::ValidateAndBuildSlotTable()
{
	InitFixedSlotArray();
	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		ThrusterStates[i].Component = nullptr;
		ThrusterStates[i].SlotId = FDroneControlContract::IndexToSlot(i);
	}

	AActor* Owner = GetOwner();
	if (!Owner)
	{
		bHasValidFourSlotLayout = false;
		return false;
	}

	TArray<UThrusterComponent*> Comps;
	Owner->GetComponents<UThrusterComponent>(Comps);

	bool bHasDuplicateOrInvalid = false;
	for (UThrusterComponent* Thr : Comps)
	{
		if (!Thr)
		{
			continue;
		}

		const EDroneThrusterSlot ResolvedSlot = Thr->GetResolvedSlotId();
		const int32 SlotIdx = FDroneControlContract::SlotToIndex(ResolvedSlot);
		if (SlotIdx == INDEX_NONE)
		{
			UE_LOG(LogTemp, Error,
				TEXT("[DroneMovement] Thruster '%s' on '%s' could not resolve a valid slot (FL/FR/BL/BR). Set SlotId explicitly."),
				*Thr->GetName(), *Owner->GetName());
			bHasDuplicateOrInvalid = true;
			continue;
		}

		if (ThrusterStates[SlotIdx].Component != nullptr)
		{
			UE_LOG(LogTemp, Error,
				TEXT("[DroneMovement] Duplicate thruster slot %s on '%s': '%s' conflicts with '%s'!"),
				*FDroneControlContract::SlotToShortName(ResolvedSlot).ToString(),
				*Owner->GetName(),
				*Thr->GetName(),
				*ThrusterStates[SlotIdx].Component->GetName());
			bHasDuplicateOrInvalid = true;
			continue;
		}

		ThrusterStates[SlotIdx].Component = Thr;
	}

	int32 MissingCount = 0;
	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		if (ThrusterStates[i].Component == nullptr)
		{
			MissingCount++;
			if (!bLoggedLayoutError)
			{
				UE_LOG(LogTemp, Error,
					TEXT("[DroneMovement] Missing thruster slot %s on '%s'. Slot left inactive without shifting remaining channels."),
					*FDroneControlContract::SlotToShortName(FDroneControlContract::IndexToSlot(i)).ToString(),
					*Owner->GetName());
			}
		}
	}

	bHasValidFourSlotLayout = (!bHasDuplicateOrInvalid && MissingCount == 0);
	if (!bHasValidFourSlotLayout)
	{
		bLoggedLayoutError = true;
	}

	UpdateYawSigns();
	ResyncDesiredArrays();
	return bHasValidFourSlotLayout;
}

void UDroneMovementComponent::UpdateYawSigns()
{
	if (!RootPrim)
	{
		RootPrim = ResolvePhysicsBody();
	}

	const FVector Com = RootPrim ? RootPrim->GetCenterOfMass() : FVector::ZeroVector;
	const FVector BodyForward = RootPrim
		? RootPrim->GetForwardVector()
		: (GetOwner() ? GetOwner()->GetActorForwardVector() : FVector::ForwardVector);

	for (int32 i = 0; i < ThrusterStates.Num(); ++i)
	{
		UThrusterComponent* Thr = ThrusterStates[i].Component;
		if (!Thr)
		{
			ThrusterStates[i].YawSign = 1.f;
			ThrusterStates[i].PitchSign = 1.f;
			continue;
		}

		const FVector LeverArm = Thr->GetThrustApplicationWorldLocation() - Com;
		const FVector TestAxis = Thr->GetSafeWorldGimbalAxis();
		const FVector TiltedThrust = Thr->GetUpVector().RotateAngleAxis(10.f, TestAxis);
		const FVector Torque = FVector::CrossProduct(LeverArm, TiltedThrust);
		ThrusterStates[i].YawSign = (Torque.Z >= 0.f) ? 1.0f : -1.0f;

		const FVector PitchAxis = Thr->GetSafeWorldPitchGimbalAxis();
		const FVector TiltedPitchThrust = Thr->GetUpVector().RotateAngleAxis(10.f, PitchAxis);
		ThrusterStates[i].PitchSign = (FVector::DotProduct(TiltedPitchThrust, BodyForward) >= 0.f) ? 1.0f : -1.0f;
	}
}

void UDroneMovementComponent::TickComponent(float DeltaTime, enum ELevelTick TickType, FActorComponentTickFunction* ThisTickFunction)
{
	Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

	if (!RootPrim)
	{
		RootPrim = ResolvePhysicsBody();
	}
	if (!RootPrim)
	{
		return;
	}

	APawn* OwnerPawn = Cast<APawn>(GetOwner());
	if (!OwnerPawn || !OwnerPawn->HasAuthority())
	{
		return;
	}

	if (bEnableAngularRateClamp)
	{
		FVector AngVelDeg = RootPrim->GetPhysicsAngularVelocityInDegrees();
		AngVelDeg.X = FMath::Clamp(AngVelDeg.X, -MaxPitchRollRateDegPerSec, MaxPitchRollRateDegPerSec);
		AngVelDeg.Y = FMath::Clamp(AngVelDeg.Y, -MaxPitchRollRateDegPerSec, MaxPitchRollRateDegPerSec);
		AngVelDeg.Z = FMath::Clamp(AngVelDeg.Z, -MaxYawRateDegPerSec, MaxYawRateDegPerSec);
		RootPrim->SetPhysicsAngularVelocityInDegrees(AngVelDeg);
	}

	ApplyThrusterForces();
}

void UDroneMovementComponent::RegisterThruster(UThrusterComponent* Thruster)
{
	if (!Thruster)
	{
		return;
	}

	InitFixedSlotArray();
	const int32 SlotIdx = FDroneControlContract::SlotToIndex(Thruster->GetResolvedSlotId());
	if (SlotIdx == INDEX_NONE)
	{
		UE_LOG(LogTemp, Error, TEXT("[DroneMovement] RegisterThruster rejected '%s': unresolved slot."), *Thruster->GetName());
		return;
	}

	if (ThrusterStates[SlotIdx].Component == Thruster)
	{
		UpdateYawSigns();
		return;
	}

	if (ThrusterStates[SlotIdx].Component != nullptr && ThrusterStates[SlotIdx].Component != Thruster)
	{
		UE_LOG(LogTemp, Error, TEXT("[DroneMovement] RegisterThruster duplicate slot %s: '%s' vs '%s'."),
			*FDroneControlContract::SlotToShortName(FDroneControlContract::IndexToSlot(SlotIdx)).ToString(),
			*Thruster->GetName(),
			*ThrusterStates[SlotIdx].Component->GetName());
		bHasValidFourSlotLayout = false;
		return;
	}

	ThrusterStates[SlotIdx].Component = Thruster;
	UpdateYawSigns();

	int32 Populated = GetPopulatedThrusterCount();
	bHasValidFourSlotLayout = (Populated == DroneSchemaConstants::NumThrusterSlots);
}

int32 UDroneMovementComponent::GetPopulatedThrusterCount() const
{
	int32 Count = 0;
	for (const FDroneThrusterState& State : ThrusterStates)
	{
		if (State.Component != nullptr)
		{
			Count++;
		}
	}
	return Count;
}

UThrusterComponent* UDroneMovementComponent::GetThrusterBySlot(EDroneThrusterSlot Slot) const
{
	return GetThrusterBySlotIndex(FDroneControlContract::SlotToIndex(Slot));
}

UThrusterComponent* UDroneMovementComponent::GetThrusterBySlotIndex(int32 SlotIndex) const
{
	if (SlotIndex >= 0 && SlotIndex < ThrusterStates.Num())
	{
		return ThrusterStates[SlotIndex].Component;
	}
	return nullptr;
}

bool UDroneMovementComponent::IsSlotOperational(int32 SlotIndex) const
{
	const UThrusterComponent* Thr = GetThrusterBySlotIndex(SlotIndex);
	return Thr != nullptr && Thr->IsOperational();
}

float UDroneMovementComponent::GetSlotEffectiveAuthority(int32 SlotIndex) const
{
	const UThrusterComponent* Thr = GetThrusterBySlotIndex(SlotIndex);
	return Thr ? Thr->GetEffectiveThrustAuthorityNormalized() : 0.f;
}

void UDroneMovementComponent::GetThrusterOperationalStates(TArray<float>& OutAuthorities) const
{
	OutAuthorities.Reset(DroneSchemaConstants::NumThrusterSlots);
	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		OutAuthorities.Add(GetSlotEffectiveAuthority(i));
	}
}

FVector UDroneMovementComponent::GetSlotLastAppliedForceWorld(int32 SlotIndex) const
{
	if (SlotIndex >= 0 && SlotIndex < ThrusterStates.Num())
	{
		return ThrusterStates[SlotIndex].LastAppliedForceWorld;
	}
	return FVector::ZeroVector;
}

float UDroneMovementComponent::ComputeHoverTrimThrottle(bool* bOutHoverFeasible) const
{
	TArray<float> UnusedPerSlotTrims;
	return ComputeHoverTrimThrottles(UnusedPerSlotTrims, bOutHoverFeasible);
}

float UDroneMovementComponent::ComputeHoverTrimThrottles(TArray<float>& OutPerSlotTrims, bool* bOutHoverFeasible,
	bool* bOutUsedMomentBalance) const
{
	float SystemMassKg = 4.0f;
	if (const ADronePawn* Drone = Cast<ADronePawn>(GetOwner()))
	{
		SystemMassKg = Drone->GetTotalCoupledSystemMassKg();
	}
	else if (RootPrim)
	{
		SystemMassKg = RootPrim->GetMass();
	}

	const float GravityMag = GetWorld() ? FMath::Abs(GetWorld()->GetGravityZ()) : DroneSchemaConstants::DefaultGravityCmS2;

	float TotalVerticalMaxThrust = 0.f;
	for (const FDroneThrusterState& State : ThrusterStates)
	{
		const UThrusterComponent* Thr = State.Component;
		if (Thr && Thr->IsOperational())
		{
			const float UpAlignment = FMath::Max(0.f, Thr->GetUpVector().Z);
			TotalVerticalMaxThrust += Thr->MaxThrust * Thr->GetEffectiveThrustAuthorityNormalized() * UpAlignment;
		}
	}

	bool bLiftFeasible = true;
	const float CollectiveTrim = FDroneControlContract::ComputeHoverTrimThrottle(SystemMassKg, GravityMag, TotalVerticalMaxThrust, &bLiftFeasible);

	OutPerSlotTrims.Init(0.f, DroneSchemaConstants::NumThrusterSlots);
	bool bAsymmetric = false;
	for (int32 i = 0; i < ThrusterStates.Num() && i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		const UThrusterComponent* Thr = ThrusterStates[i].Component;
		const bool bOp = Thr && Thr->IsOperational();
		OutPerSlotTrims[i] = bOp ? CollectiveTrim : 0.f;
		if (Thr && (!bOp || Thr->GetEffectiveThrustAuthorityNormalized() < 1.f - KINDA_SMALL_NUMBER))
		{
			bAsymmetric = true;
		}
	}

	bool bMomentFeasible = true;
	bool bUsedMomentBalance = false;
	if (bUseMomentBalancedHoverTrim && bAsymmetric && RootPrim && ThrusterStates.Num() == DroneSchemaConstants::NumThrusterSlots)
	{
		// System COM = hull COM + still-attached thruster assemblies (detached debris no longer counts).
		const float HullMass = FMath::Max(RootPrim->GetMass(), 0.01f);
		FVector WeightedCOM = RootPrim->GetCenterOfMass() * HullMass;
		float TotalMass = HullMass;
		for (const FDroneThrusterState& State : ThrusterStates)
		{
			const UThrusterComponent* Thr = State.Component;
			if (!Thr || Thr->IsDetached())
			{
				continue;
			}
			if (Thr->ThrusterAssemblyActor && Thr->ThrusterAssemblyActor->ThrusterPhysicsBody)
			{
				const float M = Thr->ThrusterAssemblyActor->GetAssemblyMassKg();
				WeightedCOM += Thr->ThrusterAssemblyActor->ThrusterPhysicsBody->GetCenterOfMass() * M;
				TotalMass += M;
			}
			else if (Thr->CollisionProxy && Thr->CollisionProxy->IsSimulatingPhysics())
			{
				const float M = Thr->CollisionProxy->GetMass();
				WeightedCOM += Thr->CollisionProxy->GetCenterOfMass() * M;
				TotalMass += M;
			}
		}
		const FVector SystemCOMWorld = WeightedCOM / TotalMass;

		const FTransform BodyTransform = RootPrim->GetComponentTransform();
		const FVector SystemCOMBody = BodyTransform.InverseTransformPositionNoScale(SystemCOMWorld);

		TArray<FVector> DirsBody;
		TArray<FVector> ArmsBody;
		TArray<float> MaxThrusts;
		DirsBody.Init(FVector::UpVector, DroneSchemaConstants::NumThrusterSlots);
		ArmsBody.Init(FVector::ZeroVector, DroneSchemaConstants::NumThrusterSlots);
		MaxThrusts.Init(0.f, DroneSchemaConstants::NumThrusterSlots);
		for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
		{
			const UThrusterComponent* Thr = ThrusterStates[i].Component;
			if (!Thr || !Thr->IsOperational())
			{
				continue;
			}
			DirsBody[i] = BodyTransform.InverseTransformVectorNoScale(Thr->GetThrustVectorForAnglesDeg(0.f, 0.f));
			ArmsBody[i] = BodyTransform.InverseTransformPositionNoScale(Thr->GetThrustApplicationWorldLocationForAnglesDeg(0.f, 0.f)) - SystemCOMBody;
			MaxThrusts[i] = Thr->MaxThrust * Thr->GetEffectiveThrustAuthorityNormalized();
		}

		TArray<float> BalancedTrims;
		bMomentFeasible = FDroneControlContract::ComputeMomentBalancedHoverTrims(
			DirsBody, ArmsBody, MaxThrusts, SystemMassKg * GravityMag, BalancedTrims);
		if (bMomentFeasible)
		{
			OutPerSlotTrims = BalancedTrims;
			bUsedMomentBalance = true;
		}
	}

	if (bOutHoverFeasible)
	{
		*bOutHoverFeasible = bLiftFeasible && bMomentFeasible;
	}
	if (bOutUsedMomentBalance)
	{
		*bOutUsedMomentBalance = bUsedMomentBalance;
	}
	return CollectiveTrim;
}

void UDroneMovementComponent::ResyncDesiredArrays()
{
	InitFixedSlotArray();
	for (int32 i = 0; i < ThrusterStates.Num(); ++i)
	{
		ThrusterStates[i].DesiredThrottle = 0.f;
		ThrusterStates[i].DesiredGimbalTarget = 0.f;
		ThrusterStates[i].DesiredPitchGimbalTarget = 0.f;
		ThrusterStates[i].CurrentThrottle = 0.f;
		ThrusterStates[i].CurrentGimbalTarget = 0.f;
		ThrusterStates[i].CurrentPitchGimbalTarget = 0.f;
		ThrusterStates[i].LastAppliedForceWorld = FVector::ZeroVector;
		ThrusterStates[i].LastAppliedForceWorldLocation = FVector::ZeroVector;
		if (ThrusterStates[i].YawSign == 0.f)
		{
			ThrusterStates[i].YawSign = 1.f;
		}
		if (ThrusterStates[i].PitchSign == 0.f)
		{
			ThrusterStates[i].PitchSign = 1.f;
		}
	}
}

void UDroneMovementComponent::ResetMovementState()
{
	InitFixedSlotArray();
	DesiredYaw = 0.f;
	DesiredPitch = 0.f;
	bExplicitGimbalTargets = false;
	bManualTestOverride = false;

	for (FDroneThrusterState& State : ThrusterStates)
	{
		if (State.Component)
		{
			State.Component->ResetForTraining();
		}
	}

	TArray<float> PerSlotTrims;
	ComputeHoverTrimThrottles(PerSlotTrims);
	for (int32 i = 0; i < ThrusterStates.Num(); ++i)
	{
		FDroneThrusterState& State = ThrusterStates[i];
		const bool bOp = State.Component && State.Component->IsOperational();
		const float NeutralThrottle = (bOp && PerSlotTrims.IsValidIndex(i)) ? PerSlotTrims[i] : 0.f;
		State.DesiredThrottle = NeutralThrottle;
		State.CurrentThrottle = NeutralThrottle;
		State.DesiredGimbalTarget = 0.f;
		State.CurrentGimbalTarget = 0.f;
		State.DesiredPitchGimbalTarget = 0.f;
		State.CurrentPitchGimbalTarget = 0.f;
		State.LastAppliedForceWorld = FVector::ZeroVector;
		State.LastAppliedForceWorldLocation = FVector::ZeroVector;
	}
}

void UDroneMovementComponent::SetDesiredThrottles(const TArray<float>& Throttles)
{
	for (int32 i = 0; i < ThrusterStates.Num(); ++i)
	{
		const float Raw = (i < Throttles.Num()) ? Throttles[i] : 0.f;
		ThrusterStates[i].DesiredThrottle = FMath::IsFinite(Raw) ? FMath::Clamp(Raw, 0.f, 1.f) : 0.f;
	}
}

void UDroneMovementComponent::SetDesiredGimbalTargets(const TArray<float>& GimbalTargets)
{
	for (int32 i = 0; i < ThrusterStates.Num(); ++i)
	{
		const float Raw = (i < GimbalTargets.Num()) ? GimbalTargets[i] : 0.f;
		ThrusterStates[i].DesiredGimbalTarget = FMath::IsFinite(Raw) ? FMath::Clamp(Raw, -1.f, 1.f) : 0.f;
	}
	bExplicitGimbalTargets = true;
}

void UDroneMovementComponent::SetDesiredPitchGimbalTargets(const TArray<float>& PitchGimbalTargets)
{
	for (int32 i = 0; i < ThrusterStates.Num(); ++i)
	{
		const float Raw = (i < PitchGimbalTargets.Num()) ? PitchGimbalTargets[i] : 0.f;
		ThrusterStates[i].DesiredPitchGimbalTarget = FMath::IsFinite(Raw) ? FMath::Clamp(Raw, -1.f, 1.f) : 0.f;
	}
	bExplicitGimbalTargets = true;
}

void UDroneMovementComponent::ClearDesiredGimbalTargets()
{
	for (FDroneThrusterState& State : ThrusterStates)
	{
		State.DesiredGimbalTarget = 0.f;
		State.DesiredPitchGimbalTarget = 0.f;
	}
	bExplicitGimbalTargets = false;
}

void UDroneMovementComponent::SetYawInput(float Yaw)
{
	DesiredYaw = FMath::IsFinite(Yaw) ? FMath::Clamp(Yaw, -1.f, 1.f) : 0.f;
	bExplicitGimbalTargets = false;
}

void UDroneMovementComponent::SetPitchInput(float Pitch)
{
	DesiredPitch = FMath::IsFinite(Pitch) ? FMath::Clamp(Pitch, -1.f, 1.f) : 0.f;
	bExplicitGimbalTargets = false;
}

void UDroneMovementComponent::ApplyThrusterForces()
{
	if (!RootPrim || !GetWorld())
	{
		return;
	}

	RootPrim->WakeRigidBody();

	const float DeltaTime = GetWorld()->GetDeltaSeconds();
	LastForceApplicationTimestampSec = GetWorld()->GetTimeSeconds();

	for (int32 i = 0; i < ThrusterStates.Num(); ++i)
	{
		FDroneThrusterState& State = ThrusterStates[i];
		UThrusterComponent* Thr = State.Component;

		if (!Thr || !Thr->IsOperational())
		{
			State.CurrentThrottle = 0.f;
			State.CurrentGimbalTarget = 0.f;
			State.CurrentPitchGimbalTarget = 0.f;
			State.LastAppliedForceWorld = FVector::ZeroVector;
			State.LastAppliedForceWorldLocation = FVector::ZeroVector;
			if (Thr && Thr->IsActive())
			{
				Thr->StopExhaustVfx(); // The component stops ticking below, so stop the exhaust explicitly.
				Thr->SetActive(false);
				Thr->SetVisibility(false, true);
			}
			continue;
		}

		const float DesiredYawGimbal = bExplicitGimbalTargets ? State.DesiredGimbalTarget : DesiredYaw * State.YawSign;
		const float DesiredPitchGimbal = bExplicitGimbalTargets ? State.DesiredPitchGimbalTarget : DesiredPitch * State.PitchSign;

		if (bInstantThrusterActuatorResponse)
		{
			State.CurrentThrottle = State.DesiredThrottle;
			State.CurrentGimbalTarget = DesiredYawGimbal;
			State.CurrentPitchGimbalTarget = DesiredPitchGimbal;
			Thr->SyncGimbalAnglesFromAlphas(State.CurrentGimbalTarget, State.CurrentPitchGimbalTarget);
		}
		else
		{
			const float SafeInterpSpeed = (ThrusterInterpSpeed <= 0.01f) ? 15.f : ThrusterInterpSpeed;
			State.CurrentGimbalTarget = FMath::FInterpTo(State.CurrentGimbalTarget, DesiredYawGimbal, DeltaTime, GimbalInterpSpeed);
			State.CurrentPitchGimbalTarget = FMath::FInterpTo(State.CurrentPitchGimbalTarget, DesiredPitchGimbal, DeltaTime, GimbalInterpSpeed);
			State.CurrentThrottle = FMath::FInterpTo(State.CurrentThrottle, State.DesiredThrottle, DeltaTime, SafeInterpSpeed);
			Thr->SetGimbalTargets(State.CurrentGimbalTarget, State.CurrentPitchGimbalTarget);
		}

		Thr->SetVisualThrottle(State.CurrentThrottle);
		const float ThrustVal = Thr->GetAppliedThrust(State.CurrentThrottle);
		const float AppliedYawDeg = State.CurrentGimbalTarget * FMath::Max(Thr->MaxGimbalAngle, 0.0f);
		const float AppliedPitchDeg = State.CurrentPitchGimbalTarget * FMath::Max(Thr->MaxPitchGimbalAngle, 0.0f);

		// Force direction AND force application point (thruster circle center relative to hinge pivot)
		// both derive strictly from the stationary pivot transform + numeric gimbal angles.
		const FVector ForceDir = Thr->GetThrustVectorForAnglesDeg(AppliedYawDeg, AppliedPitchDeg);
		const FVector ForceOrigin = Thr->GetThrustApplicationWorldLocationForAnglesDeg(AppliedYawDeg, AppliedPitchDeg);
		const FVector Force = ForceDir * ThrustVal;

		State.LastAppliedForceWorld = Force;
		State.LastAppliedForceWorldLocation = ForceOrigin;
		RootPrim->AddForceAtLocation(Force, ForceOrigin);

		if (bDrawDebugForces)
		{
			DrawDebugSphere(GetWorld(), Thr->GetGimbalPivotWorldTransform().GetLocation(), 5.f, 8, FColor::Cyan, false, 0.05f, 0, 1.5f);
			DrawDebugSphere(GetWorld(), ForceOrigin, 6.f, 8, FColor::Green, false, 0.05f, 0, 1.5f);
			DrawDebugLine(GetWorld(), ForceOrigin, ForceOrigin + Force * 0.1f, FColor::Yellow, false, 0.05f, 0, 2.0f);
		}
	}
}

void UDroneMovementComponent::ApplyYawControl(float YawInput)
{
	// Retained for Blueprint API compatibility; centralized in ApplyThrusterForces.
}

FString UDroneMovementComponent::GetThrusterOrderSignature() const
{
	FString Signature;
	const FTransform BodyWorld = RootPrim ? RootPrim->GetComponentTransform() : FTransform::Identity;
	for (int32 i = 0; i < ThrusterStates.Num(); ++i)
	{
		const UThrusterComponent* Thr = ThrusterStates[i].Component;
		const FString SlotStr = FDroneControlContract::SlotToShortName(FDroneControlContract::IndexToSlot(i)).ToString();
		if (i > 0)
		{
			Signature += TEXT("|");
		}
		if (Thr)
		{
			const FVector LocalMount = BodyWorld.InverseTransformPositionNoScale(Thr->GetComponentLocation());
			Signature += FString::Printf(TEXT("%s:%s(%.0f,%.0f,%.0f)"),
				*SlotStr, *Thr->GetName(), LocalMount.X, LocalMount.Y, LocalMount.Z);
		}
		else
		{
			Signature += FString::Printf(TEXT("%s:MISSING"), *SlotStr);
		}
	}
	return Signature;
}

void UDroneMovementComponent::GetCurrentActuatorState(TArray<float>& OutThrottles, TArray<float>& OutYawGimbals, TArray<float>& OutPitchGimbals) const
{
	OutThrottles.Reset();
	OutYawGimbals.Reset();
	OutPitchGimbals.Reset();

	OutThrottles.Reserve(ThrusterStates.Num());
	OutYawGimbals.Reserve(ThrusterStates.Num());
	OutPitchGimbals.Reserve(ThrusterStates.Num());
	for (const FDroneThrusterState& State : ThrusterStates)
	{
		const UThrusterComponent* Thr = State.Component;
		if (!Thr || !Thr->IsOperational())
		{
			OutThrottles.Add(0.f);
			OutYawGimbals.Add(0.f);
			OutPitchGimbals.Add(0.f);
		}
		else
		{
			OutThrottles.Add(FMath::Clamp(State.CurrentThrottle, 0.f, 1.f));
			OutYawGimbals.Add(FMath::Clamp(State.CurrentGimbalTarget, -1.f, 1.f));
			OutPitchGimbals.Add(FMath::Clamp(State.CurrentPitchGimbalTarget, -1.f, 1.f));
		}
	}
}

void UDroneMovementComponent::GetCurrentActuatorState(TArray<float>& OutThrottles, TArray<float>& OutGimbals) const
{
	TArray<float> UnusedPitch;
	GetCurrentActuatorState(OutThrottles, OutGimbals, UnusedPitch);
}

void UDroneMovementComponent::GetDesiredActuatorState(TArray<float>& OutThrottles, TArray<float>& OutYawGimbals, TArray<float>& OutPitchGimbals) const
{
	OutThrottles.Reset();
	OutYawGimbals.Reset();
	OutPitchGimbals.Reset();

	OutThrottles.Reserve(ThrusterStates.Num());
	OutYawGimbals.Reserve(ThrusterStates.Num());
	OutPitchGimbals.Reserve(ThrusterStates.Num());
	for (const FDroneThrusterState& State : ThrusterStates)
	{
		const UThrusterComponent* Thr = State.Component;
		if (!Thr || !Thr->IsOperational())
		{
			OutThrottles.Add(0.f);
			OutYawGimbals.Add(0.f);
			OutPitchGimbals.Add(0.f);
		}
		else
		{
			OutThrottles.Add(FMath::Clamp(State.DesiredThrottle, 0.f, 1.f));
			OutYawGimbals.Add(FMath::Clamp(State.DesiredGimbalTarget, -1.f, 1.f));
			OutPitchGimbals.Add(FMath::Clamp(State.DesiredPitchGimbalTarget, -1.f, 1.f));
		}
	}
}

void UDroneMovementComponent::GetDesiredActuatorState(TArray<float>& OutThrottles, TArray<float>& OutGimbals) const
{
	TArray<float> UnusedPitch;
	GetDesiredActuatorState(OutThrottles, OutGimbals, UnusedPitch);
}

float UDroneMovementComponent::GetAverageAbsDesiredThrottle() const
{
	if (ThrusterStates.Num() == 0) return 0.f;
	float Sum = 0.f;
	for (const FDroneThrusterState& State : ThrusterStates)
	{
		Sum += FMath::Abs(FMath::Clamp(State.DesiredThrottle, 0.f, 1.f));
	}
	return Sum / static_cast<float>(ThrusterStates.Num());
}

float UDroneMovementComponent::GetAverageAbsCurrentThrottle() const
{
	if (ThrusterStates.Num() == 0) return 0.f;
	float Sum = 0.f;
	for (const FDroneThrusterState& State : ThrusterStates)
	{
		Sum += FMath::Abs(FMath::Clamp(State.CurrentThrottle, 0.f, 1.f));
	}
	return Sum / static_cast<float>(ThrusterStates.Num());
}

float UDroneMovementComponent::GetAverageAbsDesiredGimbal() const
{
	if (ThrusterStates.Num() == 0) return 0.f;
	float Sum = 0.f;
	for (const FDroneThrusterState& State : ThrusterStates)
	{
		Sum += FMath::Abs(FMath::Clamp(State.DesiredGimbalTarget, -1.f, 1.f));
	}
	return Sum / static_cast<float>(ThrusterStates.Num());
}

float UDroneMovementComponent::GetAverageAbsCurrentGimbal() const
{
	if (ThrusterStates.Num() == 0) return 0.f;
	float Sum = 0.f;
	for (const FDroneThrusterState& State : ThrusterStates)
	{
		Sum += FMath::Abs(FMath::Clamp(State.CurrentGimbalTarget, -1.f, 1.f));
	}
	return Sum / static_cast<float>(ThrusterStates.Num());
}

float UDroneMovementComponent::GetAverageAbsDesiredPitchGimbal() const
{
	if (ThrusterStates.Num() == 0) return 0.f;
	float Sum = 0.f;
	for (const FDroneThrusterState& State : ThrusterStates)
	{
		Sum += FMath::Abs(FMath::Clamp(State.DesiredPitchGimbalTarget, -1.f, 1.f));
	}
	return Sum / static_cast<float>(ThrusterStates.Num());
}

float UDroneMovementComponent::GetAverageAbsCurrentPitchGimbal() const
{
	if (ThrusterStates.Num() == 0) return 0.f;
	float Sum = 0.f;
	for (const FDroneThrusterState& State : ThrusterStates)
	{
		Sum += FMath::Abs(FMath::Clamp(State.CurrentPitchGimbalTarget, -1.f, 1.f));
	}
	return Sum / static_cast<float>(ThrusterStates.Num());
}
