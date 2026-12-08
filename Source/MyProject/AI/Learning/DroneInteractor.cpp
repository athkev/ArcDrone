#include "DroneInteractor.h"
#include "DronePolicyEpisodeState.h"
#include "LearningAgentsObservations.h"
#include "LearningAgentsActions.h"
#include "LearningAgentsManager.h"
#include "MyProject/AI/Drone/DronePawn.h"
#include "MyProject/AI/Drone/DroneMovementComponent.h"
#include "MyProject/AI/Drone/ThrusterComponent.h"
#include "MyProject/AI/Drone/DroneSensorComponent.h"
#include "MyProject/AI/Drone/DroneHeadingObjective.h"
#include "Engine/World.h"

UDroneInteractor::UDroneInteractor()
{
	RawChannelStats.SetNum(DroneSchemaConstants::NumActions);
}

void UDroneInteractor::ResetDiagnostics()
{
	RawChannelStats.SetNum(DroneSchemaConstants::NumActions);
	for (FDroneActionChannelStats& Stat : RawChannelStats)
	{
		Stat.Reset();
	}
	TotalNonFiniteObsCount = 0;
	TotalClampedObsCount = 0;
}

FString UDroneInteractor::GetRawActionDiagnosticsSummary() const
{
	FString Summary;
	const TArray<FString>& Labels = DroneSchemaConstants::GetActionLabels();
	for (int32 i = 0; i < RawChannelStats.Num() && i < Labels.Num(); ++i)
	{
		const FDroneActionChannelStats& S = RawChannelStats[i];
		if (i > 0)
		{
			Summary += TEXT(" | ");
		}
		if (S.SampleCount > 0)
		{
			Summary += FString::Printf(TEXT("%s[min=%.2f max=%.2f mean=%.2f clamp=%lld nan=%lld]"),
				*Labels[i], S.Min, S.Max, S.GetMean(), S.ClampedCount, S.NonFiniteCount);
		}
		else
		{
			Summary += FString::Printf(TEXT("%s[no samples]"), *Labels[i]);
		}
	}
	return Summary;
}

void UDroneInteractor::SpecifyAgentObservation_Implementation(
	FLearningAgentsObservationSchemaElement& OutObservationSchemaElement,
	ULearningAgentsObservationSchema* InObservationSchema)
{
	// Schema v3 (55 floats): 12 actions (4 throttle + 4 yaw gimbal + 4 pitch gimbal) with continuous thruster authority [0..1].
	OutObservationSchemaElement = ULearningAgentsObservations::SpecifyContinuousObservation(
		InObservationSchema,
		DroneSchemaConstants::ObservationDim,
		1.0f,
		TEXT("DroneObservation"));
}

void UDroneInteractor::GatherAgentObservation_Implementation(
	FLearningAgentsObservationObjectElement& OutObservationObjectElement,
	ULearningAgentsObservationObject* InObservationObject,
	const int32 AgentId)
{
	ADronePawn* Drone = Cast<ADronePawn>(GetAgent(AgentId));
	if (!Drone)
	{
		return;
	}

	TArray<float> Obs;
	Obs.Init(0.0f, DroneSchemaConstants::ObservationDim);
	int32 Index = 0;

	const IDronePolicyEpisodeState* EpisodeState = Cast<const IDronePolicyEpisodeState>(GetOuter());
	FVector NavTargetWorld = FVector::ZeroVector;
	FVector NavLookAtWorld = FVector::ZeroVector;
	bool bNavExplicitLookAt = false;
	float NavEpisodeSpeedLimit = 0.f;
	const bool bUseTrainingNav = EpisodeState
		&& EpisodeState->GetTrainingNavigationForObs(AgentId, NavTargetWorld, NavLookAtWorld, bNavExplicitLookAt, NavEpisodeSpeedLimit);

	UPrimitiveComponent* PhysBody = Drone->GetPhysicsBody();
	const FTransform BodyTransform = PhysBody ? PhysBody->GetComponentTransform() : Drone->GetActorTransform();
	const FVector BodyLocation = BodyTransform.GetLocation();

	FVector TargetLoc = BodyLocation;
	if (bUseTrainingNav)
	{
		TargetLoc = NavTargetWorld;
	}
	else if (Drone->HasCommanderTarget())
	{
		TargetLoc = Drone->GetCommanderTargetLocation();
	}

	const float MaxSpeedForObs = FMath::Max(EpisodeState ? EpisodeState->GetMaxAllowedSpeedForObs() : 2000.f, 100.f);

	// 1.1 Target Direction in authoritative physics-body space [3 floats]
	const FVector WorldDelta = TargetLoc - BodyLocation;
	const float Distance = WorldDelta.Size();
	const FVector Direction = (Distance > KINDA_SMALL_NUMBER) ? (WorldDelta / Distance) : FVector::ForwardVector;
	const FVector LocalDir = BodyTransform.InverseTransformVectorNoScale(Direction);
	Obs[Index++] = LocalDir.X;
	Obs[Index++] = LocalDir.Y;
	Obs[Index++] = LocalDir.Z;

	// 1.2 Target Proximity [1 float]
	const float MaxDist = FMath::Max(MaxSpeedForObs, 1000.f);
	Obs[Index++] = 1.0f - FMath::Clamp(Distance / MaxDist, 0.0f, 1.0f);

	// 1.2b World Z Distance Error [1 float]
	Obs[Index++] = FMath::Clamp(WorldDelta.Z / MaxDist, -1.0f, 1.0f);

	// 1.3 Gravity Vector in physics-body space [3 floats]
	const FVector LocalGravity = BodyTransform.InverseTransformVectorNoScale(FVector::DownVector);
	Obs[Index++] = LocalGravity.X;
	Obs[Index++] = LocalGravity.Y;
	Obs[Index++] = LocalGravity.Z;

	const FVector PhysicsVelocity = PhysBody ? PhysBody->GetPhysicsLinearVelocity() : FVector::ZeroVector;

	// 2. Local Velocity [3 floats]
	const FVector LocalVelocity = BodyTransform.InverseTransformVectorNoScale(PhysicsVelocity);
	Obs[Index++] = LocalVelocity.X / MaxSpeedForObs;
	Obs[Index++] = LocalVelocity.Y / MaxSpeedForObs;
	Obs[Index++] = LocalVelocity.Z / MaxSpeedForObs;

	// 2b. World Z Velocity [1 float]
	Obs[Index++] = FMath::Clamp(PhysicsVelocity.Z / MaxSpeedForObs, -1.0f, 1.0f);

	// 3. Local Angular Velocity XYZ (deg/s / 100) [3 floats — v2 includes yaw rate Z]
	const FVector WorldAngVel = PhysBody ? PhysBody->GetPhysicsAngularVelocityInDegrees() : FVector::ZeroVector;
	const FVector LocalAngVel = BodyTransform.InverseTransformVectorNoScale(WorldAngVel);
	Obs[Index++] = LocalAngVel.X / 100.f;
	Obs[Index++] = LocalAngVel.Y / 100.f;
	Obs[Index++] = LocalAngVel.Z / 100.f;

	// 4. Thruster operational/authority state in fixed movement slot order [4 floats: FL, FR, BL, BR]
	TArray<float> ThrusterAuthorities;
	if (Drone->MovementComp)
	{
		Drone->MovementComp->GetThrusterOperationalStates(ThrusterAuthorities);
	}
	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		Obs[Index++] = (i < ThrusterAuthorities.Num()) ? ThrusterAuthorities[i] : 0.0f;
	}

	// 5. Current actuator state in fixed movement slot order [12 floats: 4 throttles + 4 yaw gimbals + 4 pitch gimbals]
	TArray<float> CurrentThrottles;
	TArray<float> CurrentYawGimbals;
	TArray<float> CurrentPitchGimbals;
	if (Drone->MovementComp)
	{
		Drone->MovementComp->GetCurrentActuatorState(CurrentThrottles, CurrentYawGimbals, CurrentPitchGimbals);
	}
	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		Obs[Index++] = (i < CurrentThrottles.Num()) ? CurrentThrottles[i] : 0.0f;
	}
	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		Obs[Index++] = (i < CurrentYawGimbals.Num()) ? CurrentYawGimbals[i] : 0.0f;
	}
	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		Obs[Index++] = (i < CurrentPitchGimbals.Num()) ? CurrentPitchGimbals[i] : 0.0f;
	}

	// 6. Closest obstacle from 16 sensor rays in physics-body space [3 floats]
	FVector LocalClosestObstacle(1.f, 1.f, 1.f);
	if (UDroneSensorComponent* Sensor = Drone->FindComponentByClass<UDroneSensorComponent>())
	{
		FHitResult ClosestHit;
		if (Sensor->GetClosestProximityHit(ClosestHit))
		{
			FVector TowardWorld = ClosestHit.ImpactPoint - BodyLocation;
			if (!TowardWorld.Normalize())
			{
				TowardWorld = (ClosestHit.TraceEnd - ClosestHit.TraceStart).GetSafeNormal();
			}
			FVector LocalUnit = BodyTransform.InverseTransformVectorNoScale(TowardWorld);
			if (!LocalUnit.Normalize())
			{
				LocalUnit = TowardWorld;
			}
			LocalClosestObstacle.X = FMath::Clamp(LocalUnit.X, -1.0f, 1.0f);
			LocalClosestObstacle.Y = FMath::Clamp(LocalUnit.Y, -1.0f, 1.0f);
			LocalClosestObstacle.Z = FMath::Clamp(LocalUnit.Z, -1.0f, 1.0f);
		}
	}
	Obs[Index++] = LocalClosestObstacle.X;
	Obs[Index++] = LocalClosestObstacle.Y;
	Obs[Index++] = LocalClosestObstacle.Z;

	// 7. Desired horizontal heading in physics-body space [3 floats] + HasLookAt [1 float]
	FVector LookAtWorld = FVector::ZeroVector;
	bool bHasLookAt = false;
	if (bUseTrainingNav)
	{
		bHasLookAt = bNavExplicitLookAt;
		LookAtWorld = NavLookAtWorld;
	}
	else
	{
		bHasLookAt = Drone->GetCommanderLookAtTarget(LookAtWorld);
	}
	const FVector DesiredLookDir = DroneHeadingObjective::GetDesiredFacingDirectionXY(Drone, bHasLookAt, LookAtWorld, TargetLoc);
	const FVector LocalDesiredHeading = BodyTransform.InverseTransformVectorNoScale(DesiredLookDir);
	Obs[Index++] = FMath::Clamp(LocalDesiredHeading.X, -1.0f, 1.0f);
	Obs[Index++] = FMath::Clamp(LocalDesiredHeading.Y, -1.0f, 1.0f);
	Obs[Index++] = FMath::Clamp(LocalDesiredHeading.Z, -1.0f, 1.0f);
	Obs[Index++] = bHasLookAt ? 1.0f : 0.0f;

	// 8. Local Acceleration in physics-body space [3 floats]
	const FVector PrevVelocity = EpisodeState ? EpisodeState->GetPreviousVelocityForObs(AgentId) : FVector::ZeroVector;
	const float ObsDeltaTime = FMath::Max(EpisodeState ? EpisodeState->GetObservationDeltaTimeForObs() : (1.0f / 20.0f), KINDA_SMALL_NUMBER);
	const FVector LocalAcceleration = BodyTransform.InverseTransformVectorNoScale((PhysicsVelocity - PrevVelocity) / ObsDeltaTime);
	Obs[Index++] = LocalAcceleration.X / (MaxSpeedForObs * 2.f);
	Obs[Index++] = LocalAcceleration.Y / (MaxSpeedForObs * 2.f);
	Obs[Index++] = LocalAcceleration.Z / (MaxSpeedForObs * 2.f);

	// 9. Previous Action Feedback [12 floats] (stored logical commands in fixed slot order)
	const TArray<float> PrevAction = EpisodeState ? EpisodeState->GetPreviousActionForObs(AgentId) : TArray<float>();
	for (int32 j = 0; j < DroneSchemaConstants::NumActions; ++j)
	{
		Obs[Index++] = (j < PrevAction.Num()) ? PrevAction[j] : 0.0f;
	}

	// 10. Speed Limit Command [2 floats]
	{
		const float CmdLimit = bUseTrainingNav ? NavEpisodeSpeedLimit : Drone->GetCommanderSpeedLimit();
		const float NormalizedLimit = (CmdLimit > 0.f)
			? FMath::Clamp(CmdLimit / FMath::Max(MaxSpeedForObs, 1.f), 0.f, 1.f)
			: 0.f;

		float SpeedOverBudget = 0.f;
		if (CmdLimit > 1.f)
		{
			const float CurrentSpd = PhysicsVelocity.Size();
			SpeedOverBudget = FMath::Clamp((CurrentSpd / CmdLimit) - 1.f, -1.f, 1.f);
		}

		Obs[Index++] = NormalizedLimit;
		Obs[Index++] = SpeedOverBudget;
	}

	check(Index == DroneSchemaConstants::ObservationDim);

	int32 StepNonFinite = 0;
	int32 StepClamped = 0;
	for (int32 k = 0; k < Obs.Num(); ++k)
	{
		if (!FMath::IsFinite(Obs[k]) || FMath::IsNaN(Obs[k]))
		{
			Obs[k] = 0.0f;
			StepNonFinite++;
		}
		else
		{
			const float ClampedVal = FMath::Clamp(Obs[k], -5.0f, 5.0f);
			if (FMath::Abs(ClampedVal - Obs[k]) > KINDA_SMALL_NUMBER)
			{
				StepClamped++;
			}
			Obs[k] = ClampedVal;
		}
	}

	TotalNonFiniteObsCount += StepNonFinite;
	TotalClampedObsCount += StepClamped;
	if (StepNonFinite > 0 && AgentId == 0)
	{
		UE_LOG(LogTemp, Error, TEXT("[DroneObs] Agent 0 produced %d non-finite observations (sanitized to 0)."), StepNonFinite);
	}

	if (IDronePolicyEpisodeState* MutableState = const_cast<IDronePolicyEpisodeState*>(EpisodeState))
	{
		MutableState->StoreAgentObservationTelemetry(AgentId, Obs, StepNonFinite, StepClamped);
	}

	OutObservationObjectElement = ULearningAgentsObservations::MakeContinuousObservation(
		InObservationObject, Obs, TEXT("DroneObservation"));
}

void UDroneInteractor::SpecifyAgentAction_Implementation(
	FLearningAgentsActionSchemaElement& OutActionSchemaElement,
	ULearningAgentsActionSchema* InActionSchema)
{
	OutActionSchemaElement = ULearningAgentsActions::SpecifyContinuousAction(
		InActionSchema,
		DroneSchemaConstants::NumActions,
		1.0f,
		TEXT("DroneAction"));
}

void UDroneInteractor::PerformAgentAction_Implementation(
	const ULearningAgentsActionObject* InActionObject,
	const FLearningAgentsActionObjectElement& InActionObjectElement,
	const int32 AgentId)
{
	ADronePawn* Drone = Cast<ADronePawn>(GetAgent(AgentId));
	if (!Drone || !Drone->MovementComp)
	{
		return;
	}

	if (!Drone->MovementComp->HasValidFourSlotLayout())
	{
		if (!bLoggedInvalidSlotLayout)
		{
			UE_LOG(LogTemp, Error,
				TEXT("[DroneInteractor] Pawn '%s' does not have a valid 4-slot thruster layout (%s). Disabling actuator commands."),
				*Drone->GetName(), *Drone->MovementComp->GetThrusterOrderSignature());
			bLoggedInvalidSlotLayout = true;
		}
		return;
	}

	TArray<float> RawActions;
	RawActions.Init(0.f, DroneSchemaConstants::NumActions);
	ULearningAgentsActions::GetContinuousAction(RawActions, InActionObject, InActionObjectElement, TEXT("DroneAction"));

	if (RawActions.Num() != DroneSchemaConstants::NumActions)
	{
		return;
	}

	IDronePolicyEpisodeState* EpisodeState = Cast<IDronePolicyEpisodeState>(GetOuter());
	const bool bUseResidual = EpisodeState ? EpisodeState->UseHoverTrimResidualActionsForControl() : true;
	const float HalfRange = EpisodeState ? EpisodeState->GetResidualThrottleHalfRangeForControl() : 0.55f;

	bool bHoverFeasible = true;
	const float HoverTrim = Drone->MovementComp->ComputeHoverTrimThrottle(&bHoverFeasible);

	const FDroneActionConversionResult Converted = FDroneControlContract::ConvertRawPolicyAction(
		RawActions,
		HoverTrim,
		bUseResidual,
		HalfRange);

	if (bRecordRawActionDiagnostics)
	{
		if (RawChannelStats.Num() != DroneSchemaConstants::NumActions)
		{
			RawChannelStats.SetNum(DroneSchemaConstants::NumActions);
		}
		for (int32 i = 0; i < DroneSchemaConstants::NumActions; ++i)
		{
			const float RawVal = RawActions[i];
			const bool bNonFinite = !FMath::IsFinite(RawVal) || FMath::IsNaN(RawVal);
			const float BoundedMin = (i < DroneSchemaConstants::NumThrusterSlots && !bUseResidual) ? 0.f : -1.f;
			const bool bClamped = !bNonFinite && (RawVal < BoundedMin || RawVal > 1.f);
			RawChannelStats[i].Record(RawVal, bClamped, bNonFinite);
		}
	}

	// Do not overwrite manual console/Blueprint test inputs (TestThrust / TestYawRotation / TestPitchRotation).
	if (Drone->MovementComp->IsManualTestOverrideActive())
	{
		return;
	}

	// Never inject random actuator noise during gameplay inference.
	Drone->MovementComp->SetDesiredThrottles(Converted.Throttles);
	Drone->MovementComp->SetDesiredGimbalTargets(Converted.Gimbals);
	Drone->MovementComp->SetDesiredPitchGimbalTargets(Converted.PitchGimbals);

	if (UWorld* World = Drone->GetWorld())
	{
		Drone->MarkInferenceUpdated(World->GetTimeSeconds());
	}

	TArray<float> AppliedActuators;
	AppliedActuators.Reserve(DroneSchemaConstants::NumActions);
	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		AppliedActuators.Add(Converted.Throttles[i]);
	}
	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		AppliedActuators.Add(Converted.Gimbals[i]);
	}
	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		AppliedActuators.Add(Converted.PitchGimbals[i]);
	}

	if (EpisodeState)
	{
		EpisodeState->StoreAgentActionTelemetry(
			AgentId,
			Converted.RawActions,
			Converted.NormalizedLogicalCommands,
			AppliedActuators,
			Converted.NonFiniteCount,
			Converted.ClampedCount);
	}
}
