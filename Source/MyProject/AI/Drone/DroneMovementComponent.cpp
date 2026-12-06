#include "DroneMovementComponent.h"
#include "DronePawn.h"
#include "GameFramework/Pawn.h"
#include "PhysicsEngine/BodyInstance.h"
#include "Algo/Sort.h"


UDroneMovementComponent::UDroneMovementComponent()
{
    PrimaryComponentTick.bCanEverTick = true;
    PrimaryComponentTick.bStartWithTickEnabled = true;
    PrimaryComponentTick.TickGroup = TG_PrePhysics;
}

void UDroneMovementComponent::BeginPlay()
{
    Super::BeginPlay();

    APawn* OwnerPawn = Cast<APawn>(GetOwner());
    if (OwnerPawn)
    {
        RootPrim = Cast<UPrimitiveComponent>(OwnerPawn->GetRootComponent());

        if (RootPrim)
        {
            // Prevent Chaos from putting the drone body to sleep after low-velocity contact.
            // A sleeping body ignores AddForceAtLocation entirely — appearing as "frozen thrust".
            // SleepFamily=Custom + Multiplier=0 tells the Chaos solver this body never sleeps.
            if (FBodyInstance* BI = RootPrim->GetBodyInstance())
            {
                BI->bStartAwake = true;
                BI->SleepFamily  = ESleepFamily::Custom;
                BI->CustomSleepThresholdMultiplier = 0.f; // Never sleep
            }
        }
        // gather thrusters in templated style
        TArray<UThrusterComponent*> comps;
        OwnerPawn->GetComponents<UThrusterComponent>(comps);
        // Keep a deterministic slot ordering so action/thruster mapping stays stable.
        Algo::Sort(comps, [](const UThrusterComponent* A, const UThrusterComponent* B)
        {
            if (!A || !B) return A != nullptr;
            return A->GetName() < B->GetName();
        });

        for (UThrusterComponent* thr : comps)
        {
            if (thr)
            {
                FDroneThrusterState state;
                state.Component = thr;
                ThrusterStates.Add(state);
            }
        }

        // Ensure internal arrays are aligned with thruster count.
        ResyncDesiredArrays();

        // Auto-detect yaw contributions based on geometry
        FVector Com = RootPrim ? RootPrim->GetCenterOfMass() : FVector::ZeroVector;
        for (int32 i = 0; i < ThrusterStates.Num(); i++)
        {
            UThrusterComponent* Thr = ThrusterStates[i].Component;
            if (!Thr) continue;

            FVector LeverArm = Thr->GetComponentLocation() - Com;
            FVector TestAxis = Thr->GetComponentTransform().TransformVectorNoScale(Thr->GimbalAxis);
            FVector TiltedThrust = Thr->GetUpVector().RotateAngleAxis(10.f, TestAxis);
            FVector Torque = FVector::CrossProduct(LeverArm, TiltedThrust);
            ThrusterStates[i].YawSign = (Torque.Z > 0.f) ? 1.0f : -1.0f;
        }
    }
}

void UDroneMovementComponent::TickComponent(float DeltaTime, enum ELevelTick TickType, FActorComponentTickFunction *ThisTickFunction)
{
    Super::TickComponent(DeltaTime, TickType, ThisTickFunction);

    if (!RootPrim)
    {
        return;
    }

    APawn* OwnerPawn = Cast<APawn>(GetOwner());
    if (!OwnerPawn || !OwnerPawn->HasAuthority())
    {
        // Thruster gimbal / throttle visuals are replicated from authority. Local movement
        // uses non-replicated desired inputs — running this on clients stomps replicated state.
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

    // Speed compliance is enforced through RL reward signal only (SpeedTrap penalty +
    // SpeedOverBudget observation). No artificial drag or counter-forces are applied here —
    // the NN must learn to self-regulate throttle/gimbal to respect speed limits.
}


void UDroneMovementComponent::RegisterThruster(UThrusterComponent* Thruster)
{
    if (Thruster)
    {
        bool bExists = false;
        for (const FDroneThrusterState& State : ThrusterStates)
        {
            if (State.Component == Thruster)
            {
                bExists = true;
                break;
            }
        }

        if (!bExists)
        {
            FDroneThrusterState state;
            state.Component = Thruster;
            ThrusterStates.Add(state);
            ResyncDesiredArrays();
        }
    }
}

void UDroneMovementComponent::ResyncDesiredArrays()
{
    int32 Count = ThrusterStates.Num();
    for (int32 i = 0; i < Count; ++i)
    {
        ThrusterStates[i].DesiredThrottle = 0.f;
        ThrusterStates[i].DesiredGimbalTarget = 0.f;
        ThrusterStates[i].CurrentThrottle = 0.f;
        ThrusterStates[i].CurrentGimbalTarget = 0.f;
        if (ThrusterStates[i].YawSign == 0.f)
        {
            ThrusterStates[i].YawSign = 1.f;
        }
    }
}

void UDroneMovementComponent::ResetMovementState()
{
	DesiredYaw = 0.f;
	bExplicitGimbalTargets = false;
	
	for (FDroneThrusterState& State : ThrusterStates)   
	{
		//State.DesiredThrottle = 0.1f; // Pre-spool to hover baseline
		//State.DesiredGimbalTarget = 0.f;
		//State.CurrentThrottle = 0.1f; // Instant spool to prevent gravity drop on spawn
		//State.CurrentGimbalTarget = 0.f;

		// Restore thruster health, clear bIsDetached, re-attach any debris mesh,
		// and re-enable the component tick so the episodic reset is fully clean.
		// Without this, thrusters disabled by DetachAndFall remain dead permanently.
		if (State.Component)
		{
			State.Component->ResetForTraining();
		}
	}
}

void UDroneMovementComponent::SetDesiredThrottles(const TArray<float>& Throttles)
{
    // preserve current gimbal targets while updating throttle values
    for (int32 i = 0; i < ThrusterStates.Num(); ++i)
    {
        ThrusterStates[i].DesiredThrottle = (i < Throttles.Num()) ? FMath::Clamp(Throttles[i], 0.f, 1.f) : 0.f;
    }
}

void UDroneMovementComponent::SetDesiredGimbalTargets(const TArray<float>& GimbalTargets)
{
    // preserve current throttle values while updating gimbal targets
    for (int32 i = 0; i < ThrusterStates.Num(); ++i)
    {
        ThrusterStates[i].DesiredGimbalTarget = (i < GimbalTargets.Num()) ? FMath::Clamp(GimbalTargets[i], -1.f, 1.f) : 0.f;
    }
    bExplicitGimbalTargets = true;
}

void UDroneMovementComponent::ClearDesiredGimbalTargets()
{
    for (FDroneThrusterState& state : ThrusterStates)
    {
        state.DesiredGimbalTarget = 0.f;
    }
    bExplicitGimbalTargets = false;
}

void UDroneMovementComponent::SetYawInput(float Yaw)
{
    DesiredYaw = FMath::Clamp(Yaw, -1.f, 1.f);
    bExplicitGimbalTargets = false;
}

void UDroneMovementComponent::ApplyThrusterForces()
{
    if (!RootPrim) return;

    // Wake the physics body if Chaos put it to sleep after a landing/collision.
    // WakeRigidBody() is a cheap no-op when the body is already awake, so calling
    // it unconditionally every frame is safe and ensures AddForceAtLocation is never discarded.
    RootPrim->WakeRigidBody();

    float DeltaTime = GetWorld()->GetDeltaSeconds();

    for (int32 i = 0; i < ThrusterStates.Num(); ++i)
    {
        FDroneThrusterState& state = ThrusterStates[i];
        UThrusterComponent* thr = state.Component;

        // No force from missing, detached, or dead thrusters (IsOperational == !bIsDetached && CurrentHealth > 0).
        if (!thr || !thr->IsOperational())
        {
            state.CurrentThrottle = 0.f;
            state.CurrentGimbalTarget = 0.f;
            if (thr && thr->IsActive())
            {
                thr->SetActive(false);
                thr->SetVisibility(false, true);
            }
            continue;
        }

        float desiredGimbal = bExplicitGimbalTargets ? state.DesiredGimbalTarget : DesiredYaw * state.YawSign;

        if (bInstantThrusterActuatorResponse)
        {
            state.CurrentThrottle = state.DesiredThrottle;
            state.CurrentGimbalTarget = desiredGimbal;
        }
        else
        {
            float SafeInterpSpeed = (ThrusterInterpSpeed <= 0.01f) ? 15.f : ThrusterInterpSpeed;
            state.CurrentGimbalTarget = FMath::FInterpTo(state.CurrentGimbalTarget, desiredGimbal, DeltaTime, GimbalInterpSpeed);
            state.CurrentThrottle = FMath::FInterpTo(state.CurrentThrottle, state.DesiredThrottle, DeltaTime, SafeInterpSpeed);
        }

        // Keep ThrusterComponent's gimbal state updated for replicated visuals/meshes.
        thr->SetGimbalTarget(state.CurrentGimbalTarget);

        const float thrustVal = thr->GetAppliedThrust(state.CurrentThrottle);

        // IMPORTANT: Use the movement-resolved gimbal command directly for physics.
        // This avoids relying on ThrusterComponent's internal tick order/interp for force direction,
        // which can make gimbal appear ineffective during training.
        const float MaxGimbalDeg = FMath::Max(thr->MaxGimbalAngle, 0.0f);
        const float AppliedGimbalDeg = state.CurrentGimbalTarget * MaxGimbalDeg;
        const FVector BaseUp = thr->GetUpVector();
        const FVector WorldGimbalAxis = thr->GetComponentTransform().TransformVectorNoScale(thr->GimbalAxis).GetSafeNormal();

        // If the gimbal axis is (nearly) parallel to thrust direction, rotating "Up" around it yields no tilt.
        // Fall back to a perpendicular axis so gimbal commands produce an observable thrust-vector change.
        FVector SafeGimbalAxis = WorldGimbalAxis.IsNearlyZero() ? thr->GetRightVector() : WorldGimbalAxis;
        const float AxisUpDot = FMath::Abs(FVector::DotProduct(SafeGimbalAxis, BaseUp));
        if (AxisUpDot > 0.95f)
        {
            const FVector Fallback = FVector::CrossProduct(BaseUp, thr->GetForwardVector()).GetSafeNormal();
            SafeGimbalAxis = Fallback.IsNearlyZero() ? thr->GetRightVector() : Fallback;
            if (bDrawDebugForces)
            {
                UE_LOG(LogTemp, Warning, TEXT("[GimbalAxisFixup] Thruster=%s AxisUpDot=%.2f UsingFallbackAxis"),
                    *thr->GetName(), AxisUpDot);
            }
        }
        const FVector ForceDir = BaseUp.RotateAngleAxis(AppliedGimbalDeg, SafeGimbalAxis);
        const FVector force = ForceDir * thrustVal;

        RootPrim->AddForceAtLocation(force, thr->GetComponentLocation());

        if (bDrawDebugForces)
        {
            DrawDebugLine(GetWorld(), thr->GetComponentLocation(), thr->GetComponentLocation() + force * 0.1f, FColor::Yellow, false, 0.05f, 0, 2.0f);
        }

        //UE_LOG(LogTemp, Warning, TEXT("Motor %d applying Thrust: %.3f (gimbal=%.3f)"), i, state.CurrentThrottle, state.CurrentGimbalTarget);
    }
}

void UDroneMovementComponent::ApplyYawControl(float YawInput)
{
    // Function functionality assumed by centralized smoothing inside ApplyThrusterForces.
    // Retained for API compatibility if blueprints invoke it.
}

FString UDroneMovementComponent::GetThrusterOrderSignature() const
{
    FString Signature;
    for (int32 i = 0; i < ThrusterStates.Num(); ++i)
    {
        const UThrusterComponent* Thr = ThrusterStates[i].Component;
        const FString Name = Thr ? Thr->GetName() : TEXT("null");
        if (i > 0)
        {
            Signature += TEXT("|");
        }
        Signature += Name;
    }
    return Signature;
}

void UDroneMovementComponent::GetCurrentActuatorState(TArray<float>& OutThrottles, TArray<float>& OutGimbals) const
{
    OutThrottles.Reset();
    OutGimbals.Reset();

    OutThrottles.Reserve(ThrusterStates.Num());
    OutGimbals.Reserve(ThrusterStates.Num());
    for (const FDroneThrusterState& State : ThrusterStates)
    {
        const UThrusterComponent* Thr = State.Component;
        if (!Thr || !Thr->IsOperational())
        {
            OutThrottles.Add(0.f);
            OutGimbals.Add(0.f);
        }
        else
        {
            OutThrottles.Add(FMath::Clamp(State.CurrentThrottle, 0.f, 1.f));
            OutGimbals.Add(FMath::Clamp(State.CurrentGimbalTarget, -1.f, 1.f));
        }
    }
}

void UDroneMovementComponent::GetDesiredActuatorState(TArray<float>& OutThrottles, TArray<float>& OutGimbals) const
{
    OutThrottles.Reset();
    OutGimbals.Reset();

    OutThrottles.Reserve(ThrusterStates.Num());
    OutGimbals.Reserve(ThrusterStates.Num());
    for (const FDroneThrusterState& State : ThrusterStates)
    {
        const UThrusterComponent* Thr = State.Component;
        if (!Thr || !Thr->IsOperational())
        {
            OutThrottles.Add(0.f);
            OutGimbals.Add(0.f);
        }
        else
        {
            OutThrottles.Add(FMath::Clamp(State.DesiredThrottle, 0.f, 1.f));
            OutGimbals.Add(FMath::Clamp(State.DesiredGimbalTarget, -1.f, 1.f));
        }
    }
}

float UDroneMovementComponent::GetAverageAbsDesiredThrottle() const
{
    if (ThrusterStates.Num() == 0) return 0.f;
    float Sum = 0.f;
    int32 Count = 0;
    for (const FDroneThrusterState& State : ThrusterStates)
    {
        Sum += FMath::Abs(FMath::Clamp(State.DesiredThrottle, 0.f, 1.f));
        Count++;
    }
    return (Count > 0) ? (Sum / Count) : 0.f;
}

float UDroneMovementComponent::GetAverageAbsCurrentThrottle() const
{
    if (ThrusterStates.Num() == 0) return 0.f;
    float Sum = 0.f;
    int32 Count = 0;
    for (const FDroneThrusterState& State : ThrusterStates)
    {
        Sum += FMath::Abs(FMath::Clamp(State.CurrentThrottle, 0.f, 1.f));
        Count++;
    }
    return (Count > 0) ? (Sum / Count) : 0.f;
}

float UDroneMovementComponent::GetAverageAbsDesiredGimbal() const
{
    if (ThrusterStates.Num() == 0) return 0.f;
    float Sum = 0.f;
    int32 Count = 0;
    for (const FDroneThrusterState& State : ThrusterStates)
    {
        Sum += FMath::Abs(FMath::Clamp(State.DesiredGimbalTarget, -1.f, 1.f));
        Count++;
    }
    return (Count > 0) ? (Sum / Count) : 0.f;
}

float UDroneMovementComponent::GetAverageAbsCurrentGimbal() const
{
    if (ThrusterStates.Num() == 0) return 0.f;
    float Sum = 0.f;
    int32 Count = 0;
    for (const FDroneThrusterState& State : ThrusterStates)
    {
        Sum += FMath::Abs(FMath::Clamp(State.CurrentGimbalTarget, -1.f, 1.f));
        Count++;
    }
    return (Count > 0) ? (Sum / Count) : 0.f;
}


