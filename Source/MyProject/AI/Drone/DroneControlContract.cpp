#include "DroneControlContract.h"

void FDroneActionChannelStats::Record(float RawVal, bool bWasClamped, bool bWasNonFinite)
{
	if (bWasNonFinite)
	{
		NonFiniteCount++;
		return;
	}
	Min = FMath::Min(Min, RawVal);
	Max = FMath::Max(Max, RawVal);
	Sum += static_cast<double>(RawVal);
	SampleCount++;
	if (bWasClamped)
	{
		ClampedCount++;
	}
}

void FDroneActionChannelStats::Reset()
{
	Min = BIG_NUMBER;
	Max = -BIG_NUMBER;
	Sum = 0.0;
	SampleCount = 0;
	ClampedCount = 0;
	NonFiniteCount = 0;
}

namespace DroneSchemaConstants
{
	const TArray<FString>& GetObservationLabels()
	{
		static const TArray<FString> Labels = {
			TEXT("TargetDirLocal_X"), TEXT("TargetDirLocal_Y"), TEXT("TargetDirLocal_Z"),
			TEXT("TargetDistanceSoft_0_1"),
			TEXT("WorldZErrorSoft_m1_1"),
			TEXT("LocalGravity_X"), TEXT("LocalGravity_Y"), TEXT("LocalGravity_Z"),
			TEXT("LocalVel_X_Norm"), TEXT("LocalVel_Y_Norm"), TEXT("LocalVel_Z_Norm"),
			TEXT("WorldZVel_Norm"),
			TEXT("LocalAngVel_Roll_deg_s_100"), TEXT("LocalAngVel_Pitch_deg_s_100"), TEXT("LocalAngVel_Yaw_deg_s_100"),
			TEXT("ThrusterAuthority_FL_0_1"), TEXT("ThrusterAuthority_FR_0_1"), TEXT("ThrusterAuthority_BL_0_1"), TEXT("ThrusterAuthority_BR_0_1"),
			TEXT("CurrentThrottle_FL_0_1"), TEXT("CurrentThrottle_FR_0_1"), TEXT("CurrentThrottle_BL_0_1"), TEXT("CurrentThrottle_BR_0_1"),
			TEXT("CurrentYawGimbal_FL_m1_1"), TEXT("CurrentYawGimbal_FR_m1_1"), TEXT("CurrentYawGimbal_BL_m1_1"), TEXT("CurrentYawGimbal_BR_m1_1"),
			TEXT("CurrentPitchGimbal_FL_m1_1"), TEXT("CurrentPitchGimbal_FR_m1_1"), TEXT("CurrentPitchGimbal_BL_m1_1"), TEXT("CurrentPitchGimbal_BR_m1_1"),
			TEXT("HeadingError_Sin"), TEXT("HeadingError_Cos"),
			TEXT("HasLookAt_Flag"),
			TEXT("DesiredHeadingRate_deg_s_100"),
			TEXT("LocalAccel_X_Norm"), TEXT("LocalAccel_Y_Norm"), TEXT("LocalAccel_Z_Norm"),
			TEXT("TargetVelLocal_X_Norm"), TEXT("TargetVelLocal_Y_Norm"), TEXT("TargetVelLocal_Z_Norm"),
			TEXT("PrevAction_0"), TEXT("PrevAction_1"), TEXT("PrevAction_2"), TEXT("PrevAction_3"),
			TEXT("PrevAction_4"), TEXT("PrevAction_5"), TEXT("PrevAction_6"), TEXT("PrevAction_7"),
			TEXT("PrevAction_8"), TEXT("PrevAction_9"), TEXT("PrevAction_10"), TEXT("PrevAction_11"),
			TEXT("NormalizedSpeedLimit_0_1"),
			TEXT("SpeedOverBudget_m1_1")
		};
		check(Labels.Num() == ObservationDim);
		return Labels;
	}

	const TArray<FString>& GetActionLabels()
	{
		static const TArray<FString> Labels = {
			TEXT("Throttle_FL"), TEXT("Throttle_FR"), TEXT("Throttle_BL"), TEXT("Throttle_BR"),
			TEXT("YawGimbal_FL"), TEXT("YawGimbal_FR"), TEXT("YawGimbal_BL"), TEXT("YawGimbal_BR"),
			TEXT("PitchGimbal_FL"), TEXT("PitchGimbal_FR"), TEXT("PitchGimbal_BL"), TEXT("PitchGimbal_BR")
		};
		check(Labels.Num() == NumActions);
		return Labels;
	}

	FString GetActionContractName(bool bUseHoverTrimResidual)
	{
		return bUseHoverTrimResidual
			? TEXT("HoverTrimResidual_2Axis_v3 (Raw[-1,1]->Throttle[0,1], Raw[-1,1]->Yaw+PitchGimbal[-1,1])")
			: TEXT("DirectClamped_2Axis_v3 (Raw[0,1]->Throttle[0,1], Raw[-1,1]->Yaw+PitchGimbal[-1,1])");
	}
}

int32 FDroneControlContract::SlotToIndex(EDroneThrusterSlot Slot)
{
	switch (Slot)
	{
	case EDroneThrusterSlot::FrontLeft:  return 0;
	case EDroneThrusterSlot::FrontRight: return 1;
	case EDroneThrusterSlot::BackLeft:   return 2;
	case EDroneThrusterSlot::BackRight:  return 3;
	default:                             return INDEX_NONE;
	}
}

EDroneThrusterSlot FDroneControlContract::IndexToSlot(int32 Index)
{
	switch (Index)
	{
	case 0:  return EDroneThrusterSlot::FrontLeft;
	case 1:  return EDroneThrusterSlot::FrontRight;
	case 2:  return EDroneThrusterSlot::BackLeft;
	case 3:  return EDroneThrusterSlot::BackRight;
	default: return EDroneThrusterSlot::Auto;
	}
}

FName FDroneControlContract::SlotToShortName(EDroneThrusterSlot Slot)
{
	switch (Slot)
	{
	case EDroneThrusterSlot::FrontLeft:  return TEXT("FL");
	case EDroneThrusterSlot::FrontRight: return TEXT("FR");
	case EDroneThrusterSlot::BackLeft:   return TEXT("BL");
	case EDroneThrusterSlot::BackRight:  return TEXT("BR");
	default:                             return TEXT("AUTO");
	}
}

FString FDroneControlContract::SlotToDisplayLabel(EDroneThrusterSlot Slot)
{
	switch (Slot)
	{
	case EDroneThrusterSlot::FrontLeft:  return TEXT("FL (Front Left)");
	case EDroneThrusterSlot::FrontRight: return TEXT("FR (Front Right)");
	case EDroneThrusterSlot::BackLeft:   return TEXT("BL (Back Left)");
	case EDroneThrusterSlot::BackRight:  return TEXT("BR (Back Right)");
	default:                             return TEXT("Auto");
	}
}

EDroneThrusterSlot FDroneControlContract::InferSlotFromComponentName(const FString& CompName)
{
	const FString Upper = CompName.ToUpper();
	if (Upper.Contains(TEXT("FL")) || Upper.Contains(TEXT("FRONTLEFT")) || Upper.Contains(TEXT("FRONT_LEFT")))
	{
		return EDroneThrusterSlot::FrontLeft;
	}
	if (Upper.Contains(TEXT("FR")) || Upper.Contains(TEXT("FRONTRIGHT")) || Upper.Contains(TEXT("FRONT_RIGHT")))
	{
		return EDroneThrusterSlot::FrontRight;
	}
	if (Upper.Contains(TEXT("BL")) || Upper.Contains(TEXT("RL")) || Upper.Contains(TEXT("BACKLEFT")) || Upper.Contains(TEXT("REARLEFT")))
	{
		return EDroneThrusterSlot::BackLeft;
	}
	if (Upper.Contains(TEXT("BR")) || Upper.Contains(TEXT("RR")) || Upper.Contains(TEXT("BACKRIGHT")) || Upper.Contains(TEXT("REARRIGHT")))
	{
		return EDroneThrusterSlot::BackRight;
	}
	return EDroneThrusterSlot::Auto;
}

float FDroneControlContract::ComputeHoverTrimThrottle(
	float TotalSystemMassKg,
	float GravityAccelCmS2,
	float TotalOperationalVerticalMaxThrust,
	bool* bOutHoverFeasible)
{
	const float SafeMass = FMath::Max(TotalSystemMassKg, 0.01f);
	const float SafeGravity = FMath::Max(FMath::Abs(GravityAccelCmS2), 1.f);
	const float RequiredLift = SafeMass * SafeGravity;

	if (TotalOperationalVerticalMaxThrust <= KINDA_SMALL_NUMBER)
	{
		if (bOutHoverFeasible)
		{
			*bOutHoverFeasible = false;
		}
		return 0.5f;
	}

	const float RawRatio = RequiredLift / TotalOperationalVerticalMaxThrust;
	if (bOutHoverFeasible)
	{
		*bOutHoverFeasible = (RawRatio <= 0.98f);
	}
	return FMath::Clamp(RawRatio, 0.05f, 0.95f);
}

bool FDroneControlContract::ComputeMomentBalancedHoverTrims(
	const TArray<FVector>& ThrustDirsBody,
	const TArray<FVector>& LeverArmsBodyCm,
	const TArray<float>& MaxThrusts,
	float RequiredLift,
	TArray<float>& OutTrims)
{
	const int32 N = MaxThrusts.Num();
	OutTrims.Init(0.f, N);
	if (N == 0 || ThrustDirsBody.Num() != N || LeverArmsBodyCm.Num() != N || RequiredLift <= KINDA_SMALL_NUMBER)
	{
		return false;
	}

	// Characteristic arm length so force and torque rows have similar magnitude (conditioning only: the
	// minimum-norm solution itself is invariant to row scaling because the torque targets are zero).
	double ArmSum = 0.0;
	int32 NumOperational = 0;
	for (int32 i = 0; i < N; ++i)
	{
		if (MaxThrusts[i] > KINDA_SMALL_NUMBER)
		{
			ArmSum += LeverArmsBodyCm[i].Size();
			++NumOperational;
		}
	}
	if (NumOperational < 3)
	{
		return false; // Fewer than 3 thrusters cannot satisfy lift + 2 torque constraints.
	}
	const double ArmRef = FMath::Max(ArmSum / static_cast<double>(NumOperational), 1.0);

	// B (3 x N): column i = wrench per unit throttle of slot i: [force Z, torque X, torque Y].
	TArray<double> B0, B1, B2;
	B0.Init(0.0, N);
	B1.Init(0.0, N);
	B2.Init(0.0, N);
	for (int32 i = 0; i < N; ++i)
	{
		if (MaxThrusts[i] <= KINDA_SMALL_NUMBER)
		{
			continue;
		}
		const FVector Dir = ThrustDirsBody[i].GetSafeNormal();
		const FVector TorquePerUnitForce = FVector::CrossProduct(LeverArmsBodyCm[i], Dir);
		const double TMax = MaxThrusts[i];
		B0[i] = Dir.Z * TMax;
		B1[i] = (TorquePerUnitForce.X / ArmRef) * TMax;
		B2[i] = (TorquePerUnitForce.Y / ArmRef) * TMax;
	}

	// M = B * B^T (3 x 3, symmetric).
	auto Dot = [N](const TArray<double>& A, const TArray<double>& C)
	{
		double Sum = 0.0;
		for (int32 i = 0; i < N; ++i) { Sum += A[i] * C[i]; }
		return Sum;
	};
	const double M00 = Dot(B0, B0), M01 = Dot(B0, B1), M02 = Dot(B0, B2);
	const double M11 = Dot(B1, B1), M12 = Dot(B1, B2), M22 = Dot(B2, B2);

	const double Det = M00 * (M11 * M22 - M12 * M12)
		- M01 * (M01 * M22 - M12 * M02)
		+ M02 * (M01 * M12 - M11 * M02);
	const double DetScale = FMath::Max(M00 * M11 * M22, 1e-12);
	if (!FMath::IsFinite(Det) || FMath::Abs(Det) <= 1e-9 * DetScale)
	{
		return false; // Rank-deficient geometry (e.g. operational thrusters collinear through the COM).
	}

	// Solve M y = [RequiredLift, 0, 0]: y = RequiredLift * first column of M^-1 (cofactors / det).
	const double InvDet = 1.0 / Det;
	const double Y0 = (M11 * M22 - M12 * M12) * InvDet * RequiredLift;
	const double Y1 = (M02 * M12 - M01 * M22) * InvDet * RequiredLift;
	const double Y2 = (M01 * M12 - M02 * M11) * InvDet * RequiredLift;

	bool bFeasible = true;
	for (int32 i = 0; i < N; ++i)
	{
		if (MaxThrusts[i] <= KINDA_SMALL_NUMBER)
		{
			OutTrims[i] = 0.f;
			continue;
		}
		const double U = B0[i] * Y0 + B1[i] * Y1 + B2[i] * Y2; // u = B^T y
		if (!FMath::IsFinite(U) || U < -1e-4 || U > 0.98)
		{
			bFeasible = false;
		}
		OutTrims[i] = static_cast<float>(FMath::Clamp(U, 0.0, 1.0));
	}
	return bFeasible;
}

FDroneActionConversionResult FDroneControlContract::ConvertRawPolicyAction(
	const TArray<float>& RawPolicyOutputs,
	float HoverTrimThrottle,
	bool bUseHoverTrimResidual,
	float ResidualHalfRange)
{
	TArray<float> PerSlotTrims;
	PerSlotTrims.Init(FMath::Clamp(HoverTrimThrottle, 0.05f, 0.95f), DroneSchemaConstants::NumThrusterSlots);
	return ConvertRawPolicyAction(RawPolicyOutputs, PerSlotTrims, bUseHoverTrimResidual, ResidualHalfRange);
}

FDroneActionConversionResult FDroneControlContract::ConvertRawPolicyAction(
	const TArray<float>& RawPolicyOutputs,
	const TArray<float>& PerSlotHoverTrims,
	bool bUseHoverTrimResidual,
	float ResidualHalfRange)
{
	FDroneActionConversionResult Result;
	Result.RawActions.Init(0.f, DroneSchemaConstants::NumActions);
	Result.NormalizedLogicalCommands.Init(0.f, DroneSchemaConstants::NumActions);
	Result.Throttles.Init(0.f, DroneSchemaConstants::NumThrusterSlots);
	Result.Gimbals.Init(0.f, DroneSchemaConstants::NumThrusterSlots);
	Result.PitchGimbals.Init(0.f, DroneSchemaConstants::NumThrusterSlots);
	Result.PerSlotHoverTrimsUsed.Init(0.5f, DroneSchemaConstants::NumThrusterSlots);
	Result.bUsedHoverTrimResidual = bUseHoverTrimResidual;

	float TrimSum = 0.f;
	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		const float InTrim = PerSlotHoverTrims.IsValidIndex(i) ? PerSlotHoverTrims[i] : 0.5f;
		Result.PerSlotHoverTrimsUsed[i] = FMath::IsFinite(InTrim) ? FMath::Clamp(InTrim, 0.f, 0.95f) : 0.5f;
		TrimSum += Result.PerSlotHoverTrimsUsed[i];
	}
	Result.HoverTrimUsed = TrimSum / static_cast<float>(DroneSchemaConstants::NumThrusterSlots);

	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		const float SlotTrim = Result.PerSlotHoverTrimsUsed[i];
		// Per-slot half-range keeps raw [-1, 1] spanning the full [0, 1] throttle range around each slot's trim.
		const float SafeHalfRange = FMath::Max(ResidualHalfRange, FMath::Max(SlotTrim, 1.f - SlotTrim));

		const float RawThrottleIn = (i < RawPolicyOutputs.Num()) ? RawPolicyOutputs[i] : 0.f;
		const bool bThrottleFinite = FMath::IsFinite(RawThrottleIn) && !FMath::IsNaN(RawThrottleIn);
		if (!bThrottleFinite)
		{
			Result.NonFiniteCount++;
		}

		const float SafeRawThrottle = bThrottleFinite ? RawThrottleIn : (bUseHoverTrimResidual ? 0.f : SlotTrim);
		Result.RawActions[i] = SafeRawThrottle;

		float AppliedThrottle = 0.f;
		float LogicalCommand = 0.f;
		if (bUseHoverTrimResidual)
		{
			const float BoundedResidual = FMath::Clamp(SafeRawThrottle, -1.f, 1.f);
			if (FMath::Abs(SafeRawThrottle - BoundedResidual) > KINDA_SMALL_NUMBER)
			{
				Result.ClampedCount++;
			}
			AppliedThrottle = FMath::Clamp(SlotTrim + BoundedResidual * SafeHalfRange, 0.f, 1.f);
			LogicalCommand = BoundedResidual;
		}
		else
		{
			AppliedThrottle = FMath::Clamp(SafeRawThrottle, 0.f, 1.f);
			if (FMath::Abs(SafeRawThrottle - AppliedThrottle) > KINDA_SMALL_NUMBER)
			{
				Result.ClampedCount++;
			}
			LogicalCommand = AppliedThrottle;
		}

		Result.Throttles[i] = AppliedThrottle;
		Result.NormalizedLogicalCommands[i] = LogicalCommand;

		// Axis 1: Yaw/Lateral Gimbal [4..7]
		const int32 YawGimbalIdx = DroneSchemaConstants::NumThrusterSlots + i;
		const float RawYawIn = (YawGimbalIdx < RawPolicyOutputs.Num()) ? RawPolicyOutputs[YawGimbalIdx] : 0.f;
		const bool bYawFinite = FMath::IsFinite(RawYawIn) && !FMath::IsNaN(RawYawIn);
		if (!bYawFinite)
		{
			Result.NonFiniteCount++;
		}

		const float SafeRawYaw = bYawFinite ? RawYawIn : 0.f;
		Result.RawActions[YawGimbalIdx] = SafeRawYaw;

		const float ClampedYaw = FMath::Clamp(SafeRawYaw, -1.f, 1.f);
		if (FMath::Abs(SafeRawYaw - ClampedYaw) > KINDA_SMALL_NUMBER)
		{
			Result.ClampedCount++;
		}

		Result.Gimbals[i] = ClampedYaw;
		Result.NormalizedLogicalCommands[YawGimbalIdx] = ClampedYaw;

		// Axis 2: Pitch Gimbal [8..11]
		const int32 PitchGimbalIdx = (DroneSchemaConstants::NumThrusterSlots * 2) + i;
		const float RawPitchIn = (PitchGimbalIdx < RawPolicyOutputs.Num()) ? RawPolicyOutputs[PitchGimbalIdx] : 0.f;
		const bool bPitchFinite = FMath::IsFinite(RawPitchIn) && !FMath::IsNaN(RawPitchIn);
		if (!bPitchFinite)
		{
			Result.NonFiniteCount++;
		}

		const float SafeRawPitch = bPitchFinite ? RawPitchIn : 0.f;
		Result.RawActions[PitchGimbalIdx] = SafeRawPitch;

		const float ClampedPitch = FMath::Clamp(SafeRawPitch, -1.f, 1.f);
		if (FMath::Abs(SafeRawPitch - ClampedPitch) > KINDA_SMALL_NUMBER)
		{
			Result.ClampedCount++;
		}

		Result.PitchGimbals[i] = ClampedPitch;
		Result.NormalizedLogicalCommands[PitchGimbalIdx] = ClampedPitch;
	}

	return Result;
}

TArray<float> FDroneControlContract::GetNeutralPreviousActionArray(float HoverTrimThrottle, bool bUseHoverTrimResidual)
{
	TArray<float> Neutral;
	Neutral.Init(0.f, DroneSchemaConstants::NumActions);
	if (!bUseHoverTrimResidual)
	{
		const float ClampedTrim = FMath::Clamp(HoverTrimThrottle, 0.05f, 0.95f);
		for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
		{
			Neutral[i] = ClampedTrim;
		}
	}
	return Neutral;
}

TArray<float> FDroneControlContract::GetNeutralAppliedActionArray(float HoverTrimThrottle)
{
	TArray<float> Neutral;
	Neutral.Init(0.f, DroneSchemaConstants::NumActions);
	const float ClampedTrim = FMath::Clamp(HoverTrimThrottle, 0.05f, 0.95f);
	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		Neutral[i] = ClampedTrim;
	}
	return Neutral;
}
