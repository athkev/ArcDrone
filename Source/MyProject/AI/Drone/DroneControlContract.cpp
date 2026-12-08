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
			TEXT("TargetProximity_0_1"),
			TEXT("WorldZError_Norm"),
			TEXT("LocalGravity_X"), TEXT("LocalGravity_Y"), TEXT("LocalGravity_Z"),
			TEXT("LocalVel_X_Norm"), TEXT("LocalVel_Y_Norm"), TEXT("LocalVel_Z_Norm"),
			TEXT("WorldZVel_Norm"),
			TEXT("LocalAngVel_Roll_deg_s_100"), TEXT("LocalAngVel_Pitch_deg_s_100"), TEXT("LocalAngVel_Yaw_deg_s_100"),
			TEXT("ThrusterAuthority_FL_0_1"), TEXT("ThrusterAuthority_FR_0_1"), TEXT("ThrusterAuthority_BL_0_1"), TEXT("ThrusterAuthority_BR_0_1"),
			TEXT("CurrentThrottle_FL_0_1"), TEXT("CurrentThrottle_FR_0_1"), TEXT("CurrentThrottle_BL_0_1"), TEXT("CurrentThrottle_BR_0_1"),
			TEXT("CurrentYawGimbal_FL_m1_1"), TEXT("CurrentYawGimbal_FR_m1_1"), TEXT("CurrentYawGimbal_BL_m1_1"), TEXT("CurrentYawGimbal_BR_m1_1"),
			TEXT("CurrentPitchGimbal_FL_m1_1"), TEXT("CurrentPitchGimbal_FR_m1_1"), TEXT("CurrentPitchGimbal_BL_m1_1"), TEXT("CurrentPitchGimbal_BR_m1_1"),
			TEXT("ClosestObstacleLocal_X"), TEXT("ClosestObstacleLocal_Y"), TEXT("ClosestObstacleLocal_Z"),
			TEXT("DesiredHeadingLocal_X"), TEXT("DesiredHeadingLocal_Y"), TEXT("DesiredHeadingLocal_Z"),
			TEXT("HasLookAt_Flag"),
			TEXT("LocalAccel_X_Norm"), TEXT("LocalAccel_Y_Norm"), TEXT("LocalAccel_Z_Norm"),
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

FDroneActionConversionResult FDroneControlContract::ConvertRawPolicyAction(
	const TArray<float>& RawPolicyOutputs,
	float HoverTrimThrottle,
	bool bUseHoverTrimResidual,
	float ResidualHalfRange)
{
	FDroneActionConversionResult Result;
	Result.RawActions.Init(0.f, DroneSchemaConstants::NumActions);
	Result.NormalizedLogicalCommands.Init(0.f, DroneSchemaConstants::NumActions);
	Result.Throttles.Init(0.f, DroneSchemaConstants::NumThrusterSlots);
	Result.Gimbals.Init(0.f, DroneSchemaConstants::NumThrusterSlots);
	Result.PitchGimbals.Init(0.f, DroneSchemaConstants::NumThrusterSlots);
	Result.bUsedHoverTrimResidual = bUseHoverTrimResidual;
	Result.HoverTrimUsed = FMath::Clamp(HoverTrimThrottle, 0.05f, 0.95f);

	const float SafeHalfRange = FMath::Max(ResidualHalfRange, FMath::Max(Result.HoverTrimUsed, 1.f - Result.HoverTrimUsed));

	for (int32 i = 0; i < DroneSchemaConstants::NumThrusterSlots; ++i)
	{
		const float RawThrottleIn = (i < RawPolicyOutputs.Num()) ? RawPolicyOutputs[i] : 0.f;
		const bool bThrottleFinite = FMath::IsFinite(RawThrottleIn) && !FMath::IsNaN(RawThrottleIn);
		if (!bThrottleFinite)
		{
			Result.NonFiniteCount++;
		}

		const float SafeRawThrottle = bThrottleFinite ? RawThrottleIn : (bUseHoverTrimResidual ? 0.f : Result.HoverTrimUsed);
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
			AppliedThrottle = FMath::Clamp(Result.HoverTrimUsed + BoundedResidual * SafeHalfRange, 0.f, 1.f);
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
