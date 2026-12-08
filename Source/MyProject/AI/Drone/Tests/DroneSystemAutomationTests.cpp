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

#endif
