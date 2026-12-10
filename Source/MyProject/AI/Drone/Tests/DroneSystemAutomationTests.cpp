#include "CoreMinimal.h"
#include "Misc/AutomationTest.h"
#include "Misc/Paths.h"
#include "HAL/FileManager.h"
#include <limits>
#include "MyProject/AI/Drone/DroneControlContract.h"
#include "MyProject/AI/Drone/DroneNavFollowUtils.h"
#include "MyProject/AI/Drone/ThrusterComponent.h"
#include "MyProject/AI/Learning/DroneLearningPolicyInit.h"
#include "MyProject/AI/Telemetry/DroneTelemetryTypes.h"

#if WITH_DEV_AUTOMATION_TESTS

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FDroneSlotMappingTest,
	"ArcDrone.ControlContract.SlotMapping",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FDroneSlotMappingTest::RunTest(const FString& Parameters)
{
	TestEqual(TEXT("FL index"), FDroneControlContract::SlotToIndex(EDroneThrusterSlot::FrontLeft), 0);
	TestEqual(TEXT("FR index"), FDroneControlContract::SlotToIndex(EDroneThrusterSlot::FrontRight), 1);
	TestEqual(TEXT("BL index"), FDroneControlContract::SlotToIndex(EDroneThrusterSlot::BackLeft), 2);
	TestEqual(TEXT("BR index"), FDroneControlContract::SlotToIndex(EDroneThrusterSlot::BackRight), 3);
	TestEqual(TEXT("Auto index"), FDroneControlContract::SlotToIndex(EDroneThrusterSlot::Auto), INDEX_NONE);

	TestEqual(TEXT("Comp_ThrusterFL"), FDroneControlContract::InferSlotFromComponentName(TEXT("Comp_ThrusterFL")), EDroneThrusterSlot::FrontLeft);
	TestEqual(TEXT("Comp_ThrusterFR"), FDroneControlContract::InferSlotFromComponentName(TEXT("Comp_ThrusterFR")), EDroneThrusterSlot::FrontRight);
	TestEqual(TEXT("Comp_ThrusterBL"), FDroneControlContract::InferSlotFromComponentName(TEXT("Comp_ThrusterBL")), EDroneThrusterSlot::BackLeft);
	TestEqual(TEXT("Comp_ThrusterBR"), FDroneControlContract::InferSlotFromComponentName(TEXT("Comp_ThrusterBR")), EDroneThrusterSlot::BackRight);
	TestEqual(TEXT("ThrusterSlot_RL"), FDroneControlContract::InferSlotFromComponentName(TEXT("ThrusterSlot_RL")), EDroneThrusterSlot::BackLeft);
	TestEqual(TEXT("ThrusterSlot_RR"), FDroneControlContract::InferSlotFromComponentName(TEXT("ThrusterSlot_RR")), EDroneThrusterSlot::BackRight);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FDroneActionContractTest,
	"ArcDrone.ControlContract.HoverTrimAndConversion",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FDroneActionContractTest::RunTest(const FString& Parameters)
{
	bool bFeasible = false;
	// 8 kg total, 980 cm/s^2 gravity -> 7840 UE force needed. 4 * 4000 = 16000 max -> 0.49 hover trim.
	const float Trim = FDroneControlContract::ComputeHoverTrimThrottle(8.0f, 980.f, 16000.f, &bFeasible);
	TestTrue(TEXT("Hover feasible with 2:1 TWR"), bFeasible);
	TestTrue(TEXT("Hover trim near 0.49"), FMath::IsNearlyEqual(Trim, 0.49f, 0.01f));

	// Impossible hover check: 8 kg needs 7840, only 6000 available -> infeasible.
	bool bInfeasibleCheck = true;
	FDroneControlContract::ComputeHoverTrimThrottle(8.0f, 980.f, 6000.f, &bInfeasibleCheck);
	TestFalse(TEXT("Insufficient thrust flagged infeasible"), bInfeasibleCheck);

	// Neutral raw policy output (all 0 in residual mode) should yield exact HoverTrim + 0 yaw/pitch gimbals.
	const TArray<float> NeutralRaw = FDroneControlContract::GetNeutralPreviousActionArray(Trim, true);
	TestEqual(TEXT("Neutral raw length"), NeutralRaw.Num(), 12);
	const FDroneActionConversionResult NeutralConv = FDroneControlContract::ConvertRawPolicyAction(NeutralRaw, Trim, true, 0.55f);
	TestEqual(TEXT("Neutral NaN count"), NeutralConv.NonFiniteCount, 0);
	TestEqual(TEXT("Neutral clamp count"), NeutralConv.ClampedCount, 0);
	for (int32 i = 0; i < 4; ++i)
	{
		TestTrue(TEXT("Throttle equals HoverTrim"), FMath::IsNearlyEqual(NeutralConv.Throttles[i], Trim, 0.001f));
		TestTrue(TEXT("Yaw gimbal equals 0"), FMath::IsNearlyZero(NeutralConv.Gimbals[i]));
		TestTrue(TEXT("Pitch gimbal equals 0"), FMath::IsNearlyZero(NeutralConv.PitchGimbals[i]));
	}

	// Non-finite + out-of-range test across all 12 channels (4 throttle + 4 yaw gimbal + 4 pitch gimbal)
	const float NaNVal = std::numeric_limits<float>::quiet_NaN();
	const float InfVal = std::numeric_limits<float>::infinity();
	TArray<float> DirtyRaw = { NaNVal, 2.5f, -2.5f, 0.0f, InfVal, -1.5f, 0.5f, 0.0f, NaNVal, 1.8f, -0.4f, 0.0f };
	const FDroneActionConversionResult DirtyConv = FDroneControlContract::ConvertRawPolicyAction(DirtyRaw, Trim, true, 0.55f);
	TestEqual(TEXT("Detected 3 non-finite channels"), DirtyConv.NonFiniteCount, 3);
	TestEqual(TEXT("Detected 4 clamped channels"), DirtyConv.ClampedCount, 4);
	TestTrue(TEXT("NaN throttle fell back to HoverTrim"), FMath::IsNearlyEqual(DirtyConv.Throttles[0], Trim, 0.001f));
	TestTrue(TEXT("NaN yaw gimbal fell back to 0"), FMath::IsNearlyZero(DirtyConv.Gimbals[0]));
	TestTrue(TEXT("NaN pitch gimbal fell back to 0"), FMath::IsNearlyZero(DirtyConv.PitchGimbals[0]));
	TestTrue(TEXT("Clamped pitch gimbal in [-1,1]"), DirtyConv.PitchGimbals[1] <= 1.f && DirtyConv.PitchGimbals[1] >= -1.f);
	TestTrue(TEXT("Clamped throttle in [0,1]"), DirtyConv.Throttles[1] <= 1.f && DirtyConv.Throttles[2] >= 0.f);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FDroneCheckpointMetadataTest,
	"ArcDrone.SchemaAndCheckpoint.MetadataCompatibility",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FDroneCheckpointMetadataTest::RunTest(const FString& Parameters)
{
	TestEqual(TEXT("Observation labels match ObservationDim"),
		DroneSchemaConstants::GetObservationLabels().Num(),
		DroneSchemaConstants::ObservationDim);
	TestEqual(TEXT("Action labels match NumActions"),
		DroneSchemaConstants::GetActionLabels().Num(),
		DroneSchemaConstants::NumActions);

	// Schema v4 layout: indices must agree with the label table (guards silent obs/label desync).
	{
		const TArray<FString>& L = DroneSchemaConstants::GetObservationLabels();
		TestEqual(TEXT("Last obs index is ObservationDim-1"), DroneSchemaConstants::ObsIdx_SpeedOverBudget, DroneSchemaConstants::ObservationDim - 1);
		TestEqual(TEXT("TargetDistanceSoft label"), L[DroneSchemaConstants::ObsIdx_TargetDistanceSoft], FString(TEXT("TargetDistanceSoft_0_1")));
		TestEqual(TEXT("HeadingError sin label"), L[DroneSchemaConstants::ObsIdx_HeadingErrorSinCos], FString(TEXT("HeadingError_Sin")));
		TestEqual(TEXT("HasLookAt label"), L[DroneSchemaConstants::ObsIdx_HasLookAtFlag], FString(TEXT("HasLookAt_Flag")));
		TestEqual(TEXT("DesiredHeadingRate label"), L[DroneSchemaConstants::ObsIdx_DesiredHeadingRate], FString(TEXT("DesiredHeadingRate_deg_s_100")));
		TestEqual(TEXT("LocalAccel label"), L[DroneSchemaConstants::ObsIdx_LocalAcceleration], FString(TEXT("LocalAccel_X_Norm")));
		TestEqual(TEXT("TargetVel label"), L[DroneSchemaConstants::ObsIdx_TargetVelocityLocal], FString(TEXT("TargetVelLocal_X_Norm")));
		TestEqual(TEXT("PrevAction label"), L[DroneSchemaConstants::ObsIdx_PreviousAction], FString(TEXT("PrevAction_0")));
		TestEqual(TEXT("SpeedLimit label"), L[DroneSchemaConstants::ObsIdx_NormalizedSpeedLimit], FString(TEXT("NormalizedSpeedLimit_0_1")));
	}

	const FString TempDir = FPaths::ProjectIntermediateDir() / TEXT("ArcDroneTestCheckpoint");
	FDroneCheckpointMetadata Expected = DroneLearningPolicyInit::BuildExpectedMetadata(nullptr, nullptr, TEXT("Phase1"));
	TestTrue(TEXT("Write schema_metadata.json"), DroneLearningPolicyInit::WriteCheckpointMetadata(TempDir, Expected));

	FDroneCheckpointMetadata ReadBack;
	TestTrue(TEXT("Read schema_metadata.json"), DroneLearningPolicyInit::ReadCheckpointMetadata(TempDir, ReadBack));

	FString Mismatch;
	TestTrue(TEXT("Matching metadata passes"), DroneLearningPolicyInit::ValidateMetadataCompatibility(ReadBack, Expected, Mismatch));

	FDroneCheckpointMetadata Altered = Expected;
	Altered.ObservationDim = 47;
	TestFalse(TEXT("Mismatched ObsDim fails"), DroneLearningPolicyInit::ValidateMetadataCompatibility(ReadBack, Altered, Mismatch));

	Altered = Expected;
	Altered.ActionDim = 8;
	TestFalse(TEXT("Mismatched ActDim fails"), DroneLearningPolicyInit::ValidateMetadataCompatibility(ReadBack, Altered, Mismatch));

	Altered = Expected;
	Altered.PhysicsProfileId = TEXT("OtherMeshProfile");
	TestFalse(TEXT("Mismatched PhysicsProfileId fails"), DroneLearningPolicyInit::ValidateMetadataCompatibility(ReadBack, Altered, Mismatch));

	IFileManager::Get().DeleteDirectory(*TempDir, false, true);
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FDroneTelemetryBufferTest,
	"ArcDrone.Telemetry.RingBufferAndCsv",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FDroneTelemetryBufferTest::RunTest(const FString& Parameters)
{
	FDroneTelemetryRingBuffer Buffer(5);
	for (int32 i = 0; i < 8; ++i)
	{
		FDroneTelemetrySnapshot S;
		S.TimestampSec = static_cast<double>(i);
		S.SampleSequence = i;
		S.DroneName = TEXT("Drone_\"Test\"");
		Buffer.Push(S);
	}

	TestEqual(TEXT("Bounded buffer size"), Buffer.Num(), 5);
	const FDroneTelemetrySnapshot* Latest = Buffer.GetLatest();
	TestNotNull(TEXT("Latest sample exists"), Latest);
	if (Latest)
	{
		TestEqual(TEXT("Latest sequence is 7"), Latest->SampleSequence, static_cast<int64>(7));
	}

	TArray<FDroneTelemetrySnapshot> Window;
	Buffer.GetChronologicalWindow(3.0f, Window);
	TestTrue(TEXT("Chronological ordering"), Window.Num() >= 3 && Window[0].TimestampSec < Window.Last().TimestampSec);

	const FString Escaped = FDroneTelemetryBuilderAndExporter::EscapeCsvField(TEXT("Drone_\"Test\""));
	TestEqual(TEXT("CSV quote escaping"), Escaped, TEXT("\"Drone_\"\"Test\"\"\""));
	TestTrue(TEXT("Frames CSV header contains explicit units"),
		FDroneTelemetryBuilderAndExporter::BuildFramesCsvHeader().Contains(TEXT("AngularVelocityYaw_deg_s")));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FDroneNavSafetyTest,
	"ArcDrone.Navigation.SafeFallbackAndStatus",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FDroneNavSafetyTest::RunTest(const FString& Parameters)
{
	FDroneNavPathState State;
	FDroneNavPathBuildParams Params;
	const EDroneNavPathResult Result = FDroneNavFollowUtils::RebuildPathIfStale(
		nullptr, nullptr, nullptr, FVector::ZeroVector, FVector(500.f, 0.f, 0.f), 1.0f, State, Params);

	TestEqual(TEXT("Null inputs return InvalidInput"), Result, EDroneNavPathResult::InvalidInput);
	TestEqual(TEXT("Never synthesizes path on invalid input"), State.CachedPathPoints.Num(), 0);
	TestEqual(TEXT("BlockedNoSafePath string"),
		FDroneNavFollowUtils::NavResultToString(EDroneNavPathResult::BlockedNoSafePath),
		TEXT("BlockedNoSafePath"));
	return true;
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FDroneGimbalPivotAndCenterTest,
	"ArcDrone.Thruster.PivotAndCircleCenterForceOrigin",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FDroneGimbalPivotAndCenterTest::RunTest(const FString& Parameters)
{
	UThrusterComponent* Thr = NewObject<UThrusterComponent>();
	TestNotNull(TEXT("Transient thruster created"), Thr);
	if (!Thr)
	{
		return false;
	}

	Thr->SetWorldLocationAndRotation(FVector(100.f, 200.f, 300.f), FRotator::ZeroRotator);
	Thr->bUseComponentOriginAsGimbalPivot = true;
	Thr->GimbalPivotLocalOffset = FVector::ZeroVector;
	Thr->bAutoDetectThrustCenterFromVisualMesh = false;
	Thr->ThrustCenterLocalOffsetFromPivot = FVector(0.f, 40.f, 0.f);
	Thr->ResolvedThrustCenterOffsetFromPivot = Thr->ThrustCenterLocalOffsetFromPivot;
	Thr->GimbalAxis = FVector(1.f, 0.f, 0.f);
	Thr->GimbalAxisPitch = FVector(0.f, 1.f, 0.f);

	const FVector ZeroOrigin = Thr->GetThrustApplicationWorldLocationForAnglesDeg(0.f, 0.f);
	TestTrue(TEXT("Zero-gimbal force origin equals pivot + offset"),
		ZeroOrigin.Equals(FVector(100.f, 240.f, 300.f), 0.01f));

	const FVector Yaw15Origin = Thr->GetThrustApplicationWorldLocationForAnglesDeg(15.f, 0.f);
	const float Radius = FVector::Dist(Thr->GetGimbalPivotWorldTransform().GetLocation(), Yaw15Origin);
	TestTrue(TEXT("Circle center stays at fixed lever radius from hinge pivot"),
		FMath::IsNearlyEqual(Radius, 40.f, 0.01f));
	TestTrue(TEXT("15 deg rotation about +X moves +Y circle center toward +Z"),
		Yaw15Origin.Z > 300.f);

	const FVector Pitch15Dir = Thr->GetThrustVectorForAnglesDeg(0.f, 15.f);
	TestTrue(TEXT("Pitch gimbal tilts thrust vector along +/-X"),
		FMath::Abs(Pitch15Dir.X) > 0.20f && Pitch15Dir.Z > 0.90f);

	return true;
}

namespace DroneMomentTrimTestUtils
{
	// Reference quad: 4 kg hull at the origin, 1 kg assemblies at (+-30, +-30, 0) cm, 6000 max thrust each, up-facing.
	static const FVector SlotPositions[4] = {
		FVector( 30.f, -30.f, 0.f), // FL
		FVector( 30.f,  30.f, 0.f), // FR
		FVector(-30.f, -30.f, 0.f), // BL
		FVector(-30.f,  30.f, 0.f), // BR
	};
	static constexpr float HullMassKg = 4.f;
	static constexpr float AssemblyMassKg = 1.f;
	static constexpr float MaxThrust = 6000.f;
	static constexpr float Gravity = 980.f;

	/** Builds solver inputs with LostSlot (INDEX_NONE = intact) removed from mass and thrust. */
	static void Build(int32 LostSlot, const FVector& ExtraCOMOffset, TArray<FVector>& OutDirs, TArray<FVector>& OutArms,
		TArray<float>& OutMax, float& OutLift)
	{
		float TotalMass = HullMassKg;
		FVector Weighted = FVector::ZeroVector;
		for (int32 i = 0; i < 4; ++i)
		{
			if (i != LostSlot)
			{
				Weighted += SlotPositions[i] * AssemblyMassKg;
				TotalMass += AssemblyMassKg;
			}
		}
		const FVector COM = Weighted / TotalMass + ExtraCOMOffset;

		OutDirs.Init(FVector::UpVector, 4);
		OutArms.SetNum(4);
		OutMax.SetNum(4);
		for (int32 i = 0; i < 4; ++i)
		{
			OutArms[i] = SlotPositions[i] - COM;
			OutMax[i] = (i == LostSlot) ? 0.f : MaxThrust;
		}
		OutLift = TotalMass * Gravity;
	}
}

IMPLEMENT_SIMPLE_AUTOMATION_TEST(
	FDroneMomentBalancedTrimTest,
	"ArcDrone.ControlContract.MomentBalancedHoverTrim",
	EAutomationTestFlags::EditorContext | EAutomationTestFlags::ProductFilter)

bool FDroneMomentBalancedTrimTest::RunTest(const FString& Parameters)
{
	using namespace DroneMomentTrimTestUtils;
	TArray<FVector> Dirs, Arms;
	TArray<float> MaxThrusts, Trims;
	float Lift = 0.f;

	// Intact symmetric quad: minimum-norm solution is the uniform collective trim (7840 / 24000 = 0.3267).
	Build(INDEX_NONE, FVector::ZeroVector, Dirs, Arms, MaxThrusts, Lift);
	TestTrue(TEXT("Intact quad feasible"), FDroneControlContract::ComputeMomentBalancedHoverTrims(Dirs, Arms, MaxThrusts, Lift, Trims));
	for (int32 i = 0; i < 4; ++i)
	{
		TestTrue(FString::Printf(TEXT("Intact trim[%d] uniform"), i), FMath::IsNearlyEqual(Trims[i], Lift / (4.f * MaxThrust), 0.002f));
	}

	// Each possible single loss: lift matches weight, zero roll/pitch torque, diagonal-opposite slot carries least.
	const int32 DiagonalOpposite[4] = { 3, 2, 1, 0 };
	for (int32 Lost = 0; Lost < 4; ++Lost)
	{
		Build(Lost, FVector::ZeroVector, Dirs, Arms, MaxThrusts, Lift);
		const bool bFeasible = FDroneControlContract::ComputeMomentBalancedHoverTrims(Dirs, Arms, MaxThrusts, Lift, Trims);
		TestTrue(FString::Printf(TEXT("Loss of slot %d feasible"), Lost), bFeasible);

		FVector NetForce = FVector::ZeroVector;
		FVector NetTorque = FVector::ZeroVector;
		for (int32 i = 0; i < 4; ++i)
		{
			const FVector F = Dirs[i] * Trims[i] * MaxThrusts[i];
			NetForce += F;
			NetTorque += FVector::CrossProduct(Arms[i], F);
		}
		TestTrue(FString::Printf(TEXT("Loss %d: lost slot trim is 0"), Lost), FMath::IsNearlyZero(Trims[Lost]));
		TestTrue(FString::Printf(TEXT("Loss %d: lift equals weight"), Lost), FMath::IsNearlyEqual(NetForce.Z, Lift, 1.f));
		TestTrue(FString::Printf(TEXT("Loss %d: zero roll torque"), Lost), FMath::Abs(NetTorque.X) < 10.f);
		TestTrue(FString::Printf(TEXT("Loss %d: zero pitch torque"), Lost), FMath::Abs(NetTorque.Y) < 10.f);

		// Expected for this geometry: side slots 0.49, diagonal-opposite 0.163.
		const int32 Opp = DiagonalOpposite[Lost];
		TestTrue(FString::Printf(TEXT("Loss %d: opposite slot trim ~0.163"), Lost), FMath::IsNearlyEqual(Trims[Opp], 0.1633f, 0.005f));
		for (int32 i = 0; i < 4; ++i)
		{
			if (i != Lost && i != Opp)
			{
				TestTrue(FString::Printf(TEXT("Loss %d: side slot %d trim ~0.49"), Lost, i), FMath::IsNearlyEqual(Trims[i], 0.49f, 0.005f));
			}
		}
	}

	// COM pushed toward the lost corner: the opposite slot would need negative thrust -> infeasible.
	Build(0, FVector(10.f, -10.f, 0.f), Dirs, Arms, MaxThrusts, Lift);
	TestFalse(TEXT("COM toward lost slot is torque-infeasible"),
		FDroneControlContract::ComputeMomentBalancedHoverTrims(Dirs, Arms, MaxThrusts, Lift, Trims));

	// Only two thrusters left: rank-deficient -> infeasible.
	Build(0, FVector::ZeroVector, Dirs, Arms, MaxThrusts, Lift);
	MaxThrusts[3] = 0.f;
	TestFalse(TEXT("Two thrusters cannot balance"),
		FDroneControlContract::ComputeMomentBalancedHoverTrims(Dirs, Arms, MaxThrusts, Lift, Trims));

	// Per-slot residual conversion: raw 0 -> each slot's trim, +1 -> 1.0, -1 -> 0.0.
	const TArray<float> SlotTrims = { 0.f, 0.49f, 0.49f, 0.1633f };
	TArray<float> Raw;
	Raw.Init(0.f, DroneSchemaConstants::NumActions);
	const FDroneActionConversionResult Neutral = FDroneControlContract::ConvertRawPolicyAction(Raw, SlotTrims, true, 0.55f);
	for (int32 i = 0; i < 4; ++i)
	{
		TestTrue(FString::Printf(TEXT("Neutral throttle[%d] equals slot trim"), i), FMath::IsNearlyEqual(Neutral.Throttles[i], SlotTrims[i], 0.001f));
	}
	for (int32 i = 0; i < 4; ++i) { Raw[i] = 1.f; }
	const FDroneActionConversionResult Full = FDroneControlContract::ConvertRawPolicyAction(Raw, SlotTrims, true, 0.55f);
	for (int32 i = 0; i < 4; ++i) { Raw[i] = -1.f; }
	const FDroneActionConversionResult Off = FDroneControlContract::ConvertRawPolicyAction(Raw, SlotTrims, true, 0.55f);
	for (int32 i = 1; i < 4; ++i)
	{
		TestTrue(FString::Printf(TEXT("Raw +1 slot %d reaches full throttle"), i), FMath::IsNearlyEqual(Full.Throttles[i], 1.f, 0.001f));
		TestTrue(FString::Printf(TEXT("Raw -1 slot %d reaches zero throttle"), i), FMath::IsNearlyZero(Off.Throttles[i], 0.001f));
	}

	// Scalar overload stays identical to a uniform per-slot array.
	const FDroneActionConversionResult Scalar = FDroneControlContract::ConvertRawPolicyAction(Raw, 0.3267f, true, 0.55f);
	TArray<float> Uniform;
	Uniform.Init(0.3267f, 4);
	const FDroneActionConversionResult Array = FDroneControlContract::ConvertRawPolicyAction(Raw, Uniform, true, 0.55f);
	for (int32 i = 0; i < 4; ++i)
	{
		TestTrue(FString::Printf(TEXT("Scalar == uniform array [%d]"), i), FMath::IsNearlyEqual(Scalar.Throttles[i], Array.Throttles[i], 1e-5f));
	}
	return true;
}

#endif
