#include "DroneTelemetryTypes.h"
#include "MyProject/AI/Drone/DronePawn.h"
#include "MyProject/AI/Drone/DroneMovementComponent.h"
#include "MyProject/AI/Drone/ThrusterComponent.h"
#include "MyProject/AI/Drone/DroneThrusterAssembly.h"
#include "MyProject/AI/Drone/DroneSensorComponent.h"
#include "MyProject/AI/Drone/DroneAIController.h"
#include "MyProject/AI/Drone/DroneConfig.h"
#include "MyProject/AI/Drone/DroneHeadingObjective.h"
#include "MyProject/AI/Learning/DroneTrainingManager.h"
#include "MyProject/AI/Learning/DroneGameplayManager.h"
#include "BehaviorTree/BlackboardComponent.h"
#include "BrainComponent.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/StaticMesh.h"
#include "Engine/World.h"
#include "Dom/JsonObject.h"
#include "Serialization/JsonSerializer.h"
#include "Serialization/JsonWriter.h"
#include "Misc/EngineVersion.h"
#include "Misc/FileHelper.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"

FDroneTelemetryRingBuffer::FDroneTelemetryRingBuffer(int32 InCapacity)
{
	SetCapacity(InCapacity);
}

void FDroneTelemetryRingBuffer::SetCapacity(int32 InCapacity)
{
	MaxCapacity = FMath::Max(InCapacity, 10);
	Clear();
}

void FDroneTelemetryRingBuffer::Push(const FDroneTelemetrySnapshot& Sample)
{
	if (Items.Num() < MaxCapacity)
	{
		Items.Add(Sample);
		WriteIndex = Items.Num() % MaxCapacity;
		if (Items.Num() == MaxCapacity)
		{
			bWrapped = true;
		}
	}
	else
	{
		Items[WriteIndex] = Sample;
		WriteIndex = (WriteIndex + 1) % MaxCapacity;
		bWrapped = true;
	}
}

void FDroneTelemetryRingBuffer::Clear()
{
	Items.Reset();
	WriteIndex = 0;
	bWrapped = false;
}

const FDroneTelemetrySnapshot* FDroneTelemetryRingBuffer::GetLatest() const
{
	if (Items.IsEmpty())
	{
		return nullptr;
	}
	if (!bWrapped)
	{
		return &Items.Last();
	}
	const int32 LastIdx = (WriteIndex - 1 + MaxCapacity) % MaxCapacity;
	return &Items[LastIdx];
}

void FDroneTelemetryRingBuffer::GetChronologicalWindow(float WindowSeconds, TArray<FDroneTelemetrySnapshot>& OutSamples) const
{
	OutSamples.Reset();
	if (Items.IsEmpty())
	{
		return;
	}

	const FDroneTelemetrySnapshot* Latest = GetLatest();
	const double MinTime = (Latest && WindowSeconds > 0.f) ? (Latest->TimestampSec - static_cast<double>(WindowSeconds)) : -BIG_NUMBER;

	const int32 Count = Items.Num();
	OutSamples.Reserve(Count);

	if (!bWrapped)
	{
		for (int32 i = 0; i < Count; ++i)
		{
			if (Items[i].TimestampSec >= MinTime)
			{
				OutSamples.Add(Items[i]);
			}
		}
	}
	else
	{
		for (int32 Offset = 0; Offset < MaxCapacity; ++Offset)
		{
			const int32 Idx = (WriteIndex + Offset) % MaxCapacity;
			if (Items[Idx].TimestampSec >= MinTime)
			{
				OutSamples.Add(Items[Idx]);
			}
		}
	}
}

FDroneTelemetrySnapshot FDroneTelemetryBuilderAndExporter::CaptureSnapshot(
	const ADronePawn* Drone,
	double RunStartWorldTimeSec,
	int64 SampleSeq)
{
	FDroneTelemetrySnapshot S;
	S.SampleSequence = SampleSeq;
	S.FrameNumber = static_cast<int64>(GFrameCounter);

	if (!Drone)
	{
		return S;
	}

	const UWorld* World = Drone->GetWorld();
	const double NowSec = World ? World->GetTimeSeconds() : 0.0;
	S.TimestampSec = FMath::Max(0.0, NowSec - RunStartWorldTimeSec);
	S.DroneName = Drone->GetName();

	UPrimitiveComponent* PhysBody = const_cast<UPrimitiveComponent*>(Drone->GetPhysicsBody());
	const FTransform BodyTransform = PhysBody ? PhysBody->GetComponentTransform() : Drone->GetActorTransform();
	S.BodyWorldPosCm = BodyTransform.GetLocation();
	S.BodyWorldRotDeg = BodyTransform.GetRotation().Rotator();

	const FVector WorldVel = PhysBody ? PhysBody->GetPhysicsLinearVelocity() : FVector::ZeroVector;
	const FVector WorldAngVel = PhysBody ? PhysBody->GetPhysicsAngularVelocityInDegrees() : FVector::ZeroVector;
	S.WorldSpeedCmS = WorldVel.Size();
	S.BodyLocalVelCmS = BodyTransform.InverseTransformVectorNoScale(WorldVel);
	S.BodyLocalAngVelDegS = BodyTransform.InverseTransformVectorNoScale(WorldAngVel);
	S.BodyLocalGravityDir = BodyTransform.InverseTransformVectorNoScale(FVector::DownVector);

	S.HullMassKg = Drone->GetHullMassKg();
	S.ConnectedAssembliesMassKg = Drone->GetConnectedAssembliesMassKg();
	S.CoupledTotalMassKg = Drone->GetTotalCoupledSystemMassKg();
	const FVector HullCOMWorld = PhysBody ? PhysBody->GetCenterOfMass() : S.BodyWorldPosCm;
	S.HullCOMLocalCm = BodyTransform.InverseTransformPositionNoScale(HullCOMWorld);
	S.EnvelopeRadiusCm = Drone->GetNavigationEnvelopeRadiusCm();
	S.EnvelopeExtentsCm = Drone->PhysicsProfile.CollisionEnvelopeExtentsCm;
	S.PhysicsProfileId = Drone->PhysicsProfile.ProfileId.ToString();

	if (Drone->MeshComp && Drone->MeshComp->GetStaticMesh())
	{
		S.VisualMeshAssetName = Drone->MeshComp->GetStaticMesh()->GetName();
	}
	else
	{
		S.VisualMeshAssetName = TEXT("None");
	}

	// Training vs Gameplay Manager inspection
	const FDroneTrainingState* TrainState = (GDroneTrainingManager != nullptr)
		? GDroneTrainingManager->FindTrainingStateForDrone(Drone)
		: nullptr;
	const ADroneGameplayManager* GameplayMgr = Drone->RegisteredGameplayManager;
	const FDroneGameplayPilotMemory* PilotMem = GameplayMgr ? GameplayMgr->FindPilotMemoryForDrone(Drone) : nullptr;

	if (TrainState && GDroneTrainingManager)
	{
		S.AgentId = TrainState->AgentId;
		S.Mode = GDroneTrainingManager->IsTraining() ? EDroneTelemetryMode::Training : EDroneTelemetryMode::Calibration;
		S.TrainingPhaseName = FString::Printf(TEXT("Phase %d"), static_cast<int32>(GDroneTrainingManager->GetCurrentTrainingPhase()) + 1);
		S.EpisodeIndex = GDroneTrainingManager->GetTotalCompletedEpisodes();
		S.EpisodeTimeSec = TrainState->TimeInEpisode;
		S.TargetWorldPosCm = TrainState->EpisodeTarget;
		S.LastStepReward = TrainState->LastStepReward;
		S.EpisodeReward = TrainState->EpisodeReward;
		S.RollingMeanReward = GDroneTrainingManager->GetRollingMeanEpisodeReward();
		S.RollingSuccessRate = GDroneTrainingManager->GetRollingSuccessRate();
		S.RewardTargetTerm = TrainState->LastTargetTerm;
		S.RewardHoverTerm = TrainState->LastHoverTerm;
		S.RewardSpinTerm = TrainState->LastSpinTerm;
		S.RewardSensorTerm = TrainState->LastSensorTerm;
		S.LastTerminationReason = TrainState->LastCompletedEpisodeReason;
		S.ActiveDisturbanceType = TrainState->ActiveDisturbanceType;
		S.DisturbanceTimestampSec = TrainState->DisturbanceTimestampSec;
		S.DisturbanceSlotIndex = TrainState->DisturbanceSlotIndex;
		S.bRecoveredFromDisturbance = TrainState->bRecoveredFromDisturbance;
		S.RecoveryDurationSec = TrainState->RecoveryDurationSec;
		S.RawPolicyActions = TrainState->RawPolicyAction;
		S.NormalizedLogicalActions = TrainState->CurrentAction;
		S.AppliedActuatorCommands = TrainState->AppliedActuatorAction;
		S.NonFiniteObsCount = TrainState->LastNonFiniteObsCount;
		S.ClampedObsCount = TrainState->LastClampedObsCount;
		S.CheckpointIdentifier = GDroneTrainingManager->GetActiveCheckpointDirectory();
		S.bHoverFeasible = TrainState->bHoverFeasibleAfterFailure;
	}
	else if (GameplayMgr)
	{
		S.Mode = EDroneTelemetryMode::GameplayInference;
		S.TargetWorldPosCm = Drone->HasCommanderTarget() ? Drone->GetCommanderTargetLocation() : S.BodyWorldPosCm;
		S.CheckpointIdentifier = GameplayMgr->GetCheckpointStatusMessage();
		if (PilotMem)
		{
			S.RawPolicyActions = PilotMem->RawPolicyAction;
			S.NormalizedLogicalActions = PilotMem->CurrentAction;
			S.AppliedActuatorCommands = PilotMem->AppliedActuatorAction;
			S.NonFiniteObsCount = PilotMem->LastNonFiniteObsCount;
			S.ClampedObsCount = PilotMem->LastClampedObsCount;
		}
	}
	else
	{
		S.TargetWorldPosCm = Drone->HasCommanderTarget() ? Drone->GetCommanderTargetLocation() : S.BodyWorldPosCm;
	}

	const FVector DeltaTarget = S.TargetWorldPosCm - S.BodyWorldPosCm;
	S.TargetDistanceCm = DeltaTarget.Size();
	S.AltitudeZErrorCm = DeltaTarget.Z;
	const FVector WorldTargetDir = (S.TargetDistanceCm > KINDA_SMALL_NUMBER) ? (DeltaTarget / S.TargetDistanceCm) : FVector::ForwardVector;
	S.TargetLocalDir = BodyTransform.InverseTransformVectorNoScale(WorldTargetDir);

	FVector LookAtWorld = FVector::ZeroVector;
	bool bHasLookAt = false;
	if (TrainState)
	{
		bHasLookAt = TrainState->bUseEpisodeLookAt;
		LookAtWorld = TrainState->EpisodeLookAtTarget;
	}
	else
	{
		bHasLookAt = Drone->GetCommanderLookAtTarget(LookAtWorld);
	}
	const FVector DesiredLookXY = DroneHeadingObjective::GetDesiredFacingDirectionXY(Drone, bHasLookAt, LookAtWorld, S.TargetWorldPosCm);
	S.DesiredHeadingLocalDir = BodyTransform.InverseTransformVectorNoScale(DesiredLookXY);
	S.DesiredHeadingErrorDeg = DroneHeadingObjective::GetHorizontalFacingErrorDegrees(Drone, DesiredLookXY);

	// Sensors
	if (const UDroneSensorComponent* Sensor = Drone->FindComponentByClass<UDroneSensorComponent>())
	{
		Sensor->GetRayTelemetrySamples(S.SensorRays);
		FHitResult ClosestHit;
		if (Sensor->GetClosestProximityHit(ClosestHit))
		{
			const FVector Toward = (ClosestHit.ImpactPoint - S.BodyWorldPosCm).GetSafeNormal();
			S.ClosestObstacleLocalDir = BodyTransform.InverseTransformVectorNoScale(Toward);
		}
	}

	// Fixed 4 Thruster Slots (always FL, FR, BL, BR — never reordered)
	TArray<float> DesThrottles, DesYawGimbals, DesPitchGimbals;
	TArray<float> CurThrottles, CurYawGimbals, CurPitchGimbals;
	if (Drone->MovementComp)
	{
		Drone->MovementComp->GetDesiredActuatorState(DesThrottles, DesYawGimbals, DesPitchGimbals);
		Drone->MovementComp->GetCurrentActuatorState(CurThrottles, CurYawGimbals, CurPitchGimbals);
		S.HoverTrimThrottle = Drone->MovementComp->ComputeHoverTrimThrottle(&S.bHoverFeasible);
		if (Drone->MovementComp->GetLastForceApplicationTimestampSec() >= 0.0)
		{
			S.bMovementApplyingForces = (NowSec - Drone->MovementComp->GetLastForceApplicationTimestampSec()) < 0.25;
		}
	}

	S.Thrusters.SetNum(DroneSchemaConstants::NumThrusterSlots);
	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		FDroneThrusterSlotSnapshot& Slot = S.Thrusters[i];
		Slot.SlotId = FDroneControlContract::IndexToSlot(i);
		Slot.SlotShortName = FDroneControlContract::SlotToShortName(Slot.SlotId);

		const UThrusterComponent* Thr = Drone->MovementComp ? Drone->MovementComp->GetThrusterBySlotIndex(i) : nullptr;
		if (!Thr)
		{
			Slot.Status = EDroneSlotOperationalStatus::MissingConfigError;
			continue;
		}

		Slot.HealthFraction = Thr->CurrentHealth;
		Slot.EffectiveAuthority = Thr->GetEffectiveThrustAuthorityNormalized();
		if (Thr->IsDetached())
		{
			Slot.Status = EDroneSlotOperationalStatus::Detached;
		}
		else if (Thr->CurrentHealth < 0.99f)
		{
			Slot.Status = EDroneSlotOperationalStatus::Degraded;
		}
		else
		{
			Slot.Status = EDroneSlotOperationalStatus::Healthy;
		}

		const FVector PivotWorldLoc = Thr->GetGimbalPivotWorldTransform().GetLocation();
		const FVector ForceAppWorldLoc = Thr->GetThrustApplicationWorldLocation();

		Slot.MountWorldPosCm = PivotWorldLoc;
		Slot.MountLocalPosCm = BodyTransform.InverseTransformPositionNoScale(PivotWorldLoc);
		Slot.PivotLocalPosCm = Slot.MountLocalPosCm;
		Slot.ForceApplicationWorldPosCm = ForceAppWorldLoc;
		Slot.ForceApplicationLocalPosCm = BodyTransform.InverseTransformPositionNoScale(ForceAppWorldLoc);

		Slot.BaseThrustDirLocal = BodyTransform.InverseTransformVectorNoScale(Thr->GetUpVector()).GetSafeNormal();
		Slot.CurrentThrustDirWorld = Thr->GetCurrentThrustVector();
		Slot.CurrentThrustDirLocal = BodyTransform.InverseTransformVectorNoScale(Slot.CurrentThrustDirWorld).GetSafeNormal();
		Slot.GimbalAxisLocal = BodyTransform.InverseTransformVectorNoScale(Thr->GetSafeWorldGimbalAxis()).GetSafeNormal();
		Slot.PitchGimbalAxisLocal = BodyTransform.InverseTransformVectorNoScale(Thr->GetSafeWorldPitchGimbalAxis()).GetSafeNormal();

		Slot.CommandedThrottle = (i < DesThrottles.Num()) ? DesThrottles[i] : 0.f;
		Slot.AppliedThrottle = (i < CurThrottles.Num()) ? CurThrottles[i] : 0.f;
		Slot.CommandedGimbalAlpha = (i < DesYawGimbals.Num()) ? DesYawGimbals[i] : 0.f;
		Slot.ActualGimbalDeg = Thr->GetCurrentGimbalAngleDeg();
		Slot.CommandedPitchGimbalAlpha = (i < DesPitchGimbals.Num()) ? DesPitchGimbals[i] : 0.f;
		Slot.ActualPitchGimbalDeg = Thr->GetCurrentPitchGimbalAngleDeg();
		Slot.MaxThrust = Thr->MaxThrust;
		Slot.AppliedThrust = Thr->GetAppliedThrust(Slot.AppliedThrottle);
		Slot.AppliedForceWorld = Drone->MovementComp ? Drone->MovementComp->GetSlotLastAppliedForceWorld(i) : FVector::ZeroVector;
		Slot.TorqueAboutHullCOM = FVector::CrossProduct(Slot.ForceApplicationWorldPosCm - HullCOMWorld, Slot.AppliedForceWorld);

		if (Thr->ThrusterAssemblyActor && IsValid(Thr->ThrusterAssemblyActor))
		{
			Slot.bAssemblyAttached = !Thr->ThrusterAssemblyActor->IsAssemblyDetached();
			Slot.DebrisWorldPosCm = Thr->ThrusterAssemblyActor->GetActorLocation();
			Slot.DebrisLocalPosCm = BodyTransform.InverseTransformPositionNoScale(Slot.DebrisWorldPosCm);
		}
		else
		{
			Slot.bAssemblyAttached = !Thr->IsDetached();
			Slot.DebrisWorldPosCm = Slot.MountWorldPosCm;
			Slot.DebrisLocalPosCm = Slot.MountLocalPosCm;
		}
	}

	// AI / Behavior Tree state
	if (const ADroneAIController* AI = Cast<ADroneAIController>(Drone->GetController()))
	{
		const FDronePilotDiagnosticReport Diag = AI->BuildPilotDiagnosticReport();
		S.AIControllerName = AI->GetName();
		S.bPossessed = Diag.bControllerPossessesPawn;
		S.bBrainRunning = Diag.bBrainRunning;
		S.bBlackboardValid = Diag.bBlackboardValid;
		S.bGameplayManagerReady = Diag.bPolicyReady;
		S.bRegisteredForInference = Diag.bDroneRegisteredForInference;
		S.LastInferenceAgeSec = Diag.LastInferenceAgeSec;
		S.bMovementApplyingForces = Diag.bMovementApplyingForces || S.bMovementApplyingForces;

		if (Diag.bBrainRunning && S.Mode != EDroneTelemetryMode::Training)
		{
			S.Mode = EDroneTelemetryMode::BehaviorTreeControlled;
		}

		if (const UBlackboardComponent* BB = AI->GetBlackboardComponent())
		{
			const AActor* TargetActor = Cast<AActor>(BB->GetValueAsObject(AI->TargetActorKeyName));
			S.BTTargetActorName = TargetActor ? TargetActor->GetName() : TEXT("None");
			S.bBTCanSeeTarget = BB->GetValueAsBool(AI->CanSeeTargetKeyName);
			S.LastKnownTargetLocation = BB->GetValueAsVector(AI->LastKnownLocationKeyName);
			S.PredictedInvestigateLocation = BB->GetValueAsVector(AI->PredictedInvestigateLocationKeyName);
			S.NavRouteStatus = BB->GetValueAsString(AI->NavRouteStatusKeyName);
			if (S.NavRouteStatus.IsEmpty())
			{
				S.NavRouteStatus = TEXT("Unknown");
			}
		}
	}
	else if (GameplayMgr)
	{
		S.bGameplayManagerReady = GameplayMgr->IsPolicyReady();
		S.bRegisteredForInference = GameplayMgr->IsDroneRegistered(Drone);
	}

	S.CommanderMoveTarget = Drone->HasCommanderTarget() ? Drone->GetCommanderTargetLocation() : FVector::ZeroVector;
	S.bHasCommanderLookAt = Drone->GetCommanderLookAtTarget(S.CommanderLookAtTarget);
	S.CommanderSpeedLimitCmS = Drone->GetCommanderSpeedLimit();

	return S;
}

FString FDroneTelemetryBuilderAndExporter::EscapeCsvField(const FString& In)
{
	FString Out = In;
	Out.ReplaceInline(TEXT("\""), TEXT("\"\""));
	return FString::Printf(TEXT("\"%s\""), *Out);
}

FString FDroneTelemetryBuilderAndExporter::BuildFramesCsvHeader()
{
	return TEXT("Timestamp_s,SampleSeq,DroneName,Mode,EpisodeIndex,EpisodeTime_s,")
		TEXT("BodyPosX_cm,BodyPosY_cm,BodyPosZ_cm,Roll_deg,Pitch_deg,Yaw_deg,")
		TEXT("Speed_cm_s,LocalVelX_cm_s,LocalVelY_cm_s,LocalVelZ_cm_s,")
		TEXT("AngularVelocityRoll_deg_s,AngularVelocityPitch_deg_s,AngularVelocityYaw_deg_s,")
		TEXT("HullMass_kg,CoupledMass_kg,TargetDist_cm,AltitudeZError_cm,HeadingError_deg,")
		TEXT("Throttle_FL_0_1,Throttle_FR_0_1,Throttle_BL_0_1,Throttle_BR_0_1,")
		TEXT("YawGimbal_FL_deg,YawGimbal_FR_deg,YawGimbal_BL_deg,YawGimbal_BR_deg,")
		TEXT("PitchGimbal_FL_deg,PitchGimbal_FR_deg,PitchGimbal_BL_deg,PitchGimbal_BR_deg,")
		TEXT("Health_FL_0_1,Health_FR_0_1,Health_BL_0_1,Health_BR_0_1,")
		TEXT("StepReward,EpisodeReward,RollingMeanReward,RollingSuccessRate,NavRouteStatus\n");
}

FString FDroneTelemetryBuilderAndExporter::FormatSnapshotAsCsvRow(const FDroneTelemetrySnapshot& S)
{
	auto T = [&S](int32 Idx) -> const FDroneThrusterSlotSnapshot&
	{
		static FDroneThrusterSlotSnapshot EmptySlot;
		return (Idx >= 0 && Idx < S.Thrusters.Num()) ? S.Thrusters[Idx] : EmptySlot;
	};

	return FString::Printf(
		TEXT("%.4f,%lld,%s,%d,%d,%.3f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.2f,%.2f,%.2f,%.4f,%.4f,%.4f,%.4f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.2f,%.3f,%.3f,%.3f,%.3f,%.4f,%.3f,%.3f,%.4f,%s\n"),
		S.TimestampSec,
		S.SampleSequence,
		*EscapeCsvField(S.DroneName),
		static_cast<int32>(S.Mode),
		S.EpisodeIndex,
		S.EpisodeTimeSec,
		S.BodyWorldPosCm.X, S.BodyWorldPosCm.Y, S.BodyWorldPosCm.Z,
		S.BodyWorldRotDeg.Roll, S.BodyWorldRotDeg.Pitch, S.BodyWorldRotDeg.Yaw,
		S.WorldSpeedCmS,
		S.BodyLocalVelCmS.X, S.BodyLocalVelCmS.Y, S.BodyLocalVelCmS.Z,
		S.BodyLocalAngVelDegS.X, S.BodyLocalAngVelDegS.Y, S.BodyLocalAngVelDegS.Z,
		S.HullMassKg, S.CoupledTotalMassKg,
		S.TargetDistanceCm, S.AltitudeZErrorCm, S.DesiredHeadingErrorDeg,
		T(0).AppliedThrottle, T(1).AppliedThrottle, T(2).AppliedThrottle, T(3).AppliedThrottle,
		T(0).ActualGimbalDeg, T(1).ActualGimbalDeg, T(2).ActualGimbalDeg, T(3).ActualGimbalDeg,
		T(0).ActualPitchGimbalDeg, T(1).ActualPitchGimbalDeg, T(2).ActualPitchGimbalDeg, T(3).ActualPitchGimbalDeg,
		T(0).HealthFraction, T(1).HealthFraction, T(2).HealthFraction, T(3).HealthFraction,
		S.LastStepReward, S.EpisodeReward, S.RollingMeanReward, S.RollingSuccessRate,
		*EscapeCsvField(S.NavRouteStatus));
}

FString FDroneTelemetryBuilderAndExporter::BuildEpisodesCsvHeader()
{
	return TEXT("EpisodeIndex,TerminationReason,EpisodeReward,RollingMeanReward,RollingSuccessRate,Duration_s,DisturbanceType,RecoveryTime_s,Recovered\n");
}

FString FDroneTelemetryBuilderAndExporter::FormatEpisodeAsCsvRow(const FDroneEpisodeSummaryRecord& Ep)
{
	return FString::Printf(
		TEXT("%d,%s,%.3f,%.3f,%.4f,%.3f,%s,%.3f,%d\n"),
		Ep.EpisodeIndex,
		*EscapeCsvField(Ep.TerminationReason),
		Ep.EpisodeReward,
		Ep.RollingMeanReward,
		Ep.RollingSuccessRate,
		Ep.DurationSec,
		*EscapeCsvField(Ep.DisturbanceType.ToString()),
		Ep.RecoveryDurationSec,
		Ep.bRecovered ? 1 : 0);
}

bool FDroneTelemetryBuilderAndExporter::WriteMetadataJson(
	const FString& OutputDir,
	const FString& RunId,
	const FDroneTelemetrySnapshot& InitialSample,
	float SampleRateHz)
{
	IFileManager::Get().MakeDirectory(*OutputDir, true);
	TSharedRef<FJsonObject> Root = MakeShared<FJsonObject>();
	Root->SetStringField(TEXT("run_id"), RunId);
	Root->SetStringField(TEXT("timestamp_utc"), FDateTime::UtcNow().ToIso8601());
	Root->SetStringField(TEXT("engine_version"), FEngineVersion::Current().ToString());
	Root->SetStringField(TEXT("visual_mesh_asset"), InitialSample.VisualMeshAssetName);
	Root->SetStringField(TEXT("physics_profile_id"), InitialSample.PhysicsProfileId);
	Root->SetNumberField(TEXT("hull_mass_kg"), InitialSample.HullMassKg);
	Root->SetNumberField(TEXT("coupled_total_mass_kg"), InitialSample.CoupledTotalMassKg);
	Root->SetNumberField(TEXT("envelope_radius_cm"), InitialSample.EnvelopeRadiusCm);
	Root->SetNumberField(TEXT("observation_schema_version"), InitialSample.ObsSchemaVersion);
	Root->SetNumberField(TEXT("action_schema_version"), InitialSample.ActSchemaVersion);
	Root->SetStringField(TEXT("checkpoint_identifier"), InitialSample.CheckpointIdentifier);
	Root->SetStringField(TEXT("training_phase"), InitialSample.TrainingPhaseName);
	Root->SetNumberField(TEXT("sample_rate_hz"), SampleRateHz);
	Root->SetStringField(TEXT("distance_unit"), TEXT("cm"));
	Root->SetStringField(TEXT("angle_unit"), TEXT("deg"));
	Root->SetStringField(TEXT("mass_unit"), TEXT("kg"));

	TArray<TSharedPtr<FJsonValue>> SlotsArr;
	for (const FDroneThrusterSlotSnapshot& Slot : InitialSample.Thrusters)
	{
		TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
		Obj->SetStringField(TEXT("slot_id"), Slot.SlotShortName.ToString());
		Obj->SetNumberField(TEXT("mount_local_x_cm"), Slot.MountLocalPosCm.X);
		Obj->SetNumberField(TEXT("mount_local_y_cm"), Slot.MountLocalPosCm.Y);
		Obj->SetNumberField(TEXT("mount_local_z_cm"), Slot.MountLocalPosCm.Z);
		Obj->SetNumberField(TEXT("max_thrust_ue"), Slot.MaxThrust);
		SlotsArr.Add(MakeShared<FJsonValueObject>(Obj));
	}
	Root->SetArrayField(TEXT("thruster_slots"), SlotsArr);

	FString OutJson;
	TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&OutJson);
	if (!FJsonSerializer::Serialize(Root, Writer))
	{
		return false;
	}
	return FFileHelper::SaveStringToFile(OutJson, *(OutputDir / TEXT("metadata.json")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
}

bool FDroneTelemetryBuilderAndExporter::WriteEventsJson(
	const FString& OutputDir,
	const TArray<FDroneDisturbanceEventRecord>& Events)
{
	IFileManager::Get().MakeDirectory(*OutputDir, true);
	TSharedRef<FJsonObject> Root = MakeShared<FJsonObject>();
	TArray<TSharedPtr<FJsonValue>> Arr;

	for (const FDroneDisturbanceEventRecord& Ev : Events)
	{
		TSharedRef<FJsonObject> Obj = MakeShared<FJsonObject>();
		Obj->SetNumberField(TEXT("timestamp_s"), Ev.TimestampSec);
		Obj->SetNumberField(TEXT("episode_index"), Ev.EpisodeIndex);
		Obj->SetStringField(TEXT("event_type"), Ev.EventType.ToString());
		Obj->SetStringField(TEXT("slot_id"), Ev.SlotShortName.ToString());
		Obj->SetNumberField(TEXT("assembly_pos_x_cm"), Ev.AssemblyWorldPosCm.X);
		Obj->SetNumberField(TEXT("assembly_pos_y_cm"), Ev.AssemblyWorldPosCm.Y);
		Obj->SetNumberField(TEXT("assembly_pos_z_cm"), Ev.AssemblyWorldPosCm.Z);
		Obj->SetNumberField(TEXT("point_vel_x_cm_s"), Ev.InheritedPointVelCmS.X);
		Obj->SetNumberField(TEXT("point_vel_y_cm_s"), Ev.InheritedPointVelCmS.Y);
		Obj->SetNumberField(TEXT("point_vel_z_cm_s"), Ev.InheritedPointVelCmS.Z);
		Obj->SetNumberField(TEXT("recovery_duration_s"), Ev.RecoveryDurationSec);
		Obj->SetBoolField(TEXT("recovered"), Ev.bRecovered);
		Arr.Add(MakeShared<FJsonValueObject>(Obj));
	}
	Root->SetArrayField(TEXT("events"), Arr);

	FString OutJson;
	TSharedRef<TJsonWriter<>> Writer = TJsonWriterFactory<>::Create(&OutJson);
	if (!FJsonSerializer::Serialize(Root, Writer))
	{
		return false;
	}
	return FFileHelper::SaveStringToFile(OutJson, *(OutputDir / TEXT("events.json")), FFileHelper::EEncodingOptions::ForceUTF8WithoutBOM);
}
