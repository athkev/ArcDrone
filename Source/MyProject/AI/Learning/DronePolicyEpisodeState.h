#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "DronePolicyEpisodeState.generated.h"

UINTERFACE(MinimalAPI, NotBlueprintable)
class UDronePolicyEpisodeState : public UInterface
{
	GENERATED_BODY()
};

/** Implemented by managers that drive UDroneInteractor so observation memory and action contract match between training and gameplay. */
class MYPROJECT_API IDronePolicyEpisodeState
{
	GENERATED_BODY()

public:
	virtual const TArray<float>& GetPreviousActionForObs(int32 AgentId) const = 0;
	virtual FVector GetPreviousVelocityForObs(int32 AgentId) const = 0;
	virtual float GetObservationDeltaTimeForObs() const = 0;
	virtual void StoreAgentActionForObs(int32 AgentId, const TArray<float>& Action) = 0;
	virtual float GetMaxAllowedSpeedForObs() const { return 2000.f; }

	virtual bool UseHoverTrimResidualActionsForControl() const { return true; }
	virtual float GetResidualThrottleHalfRangeForControl() const { return 0.55f; }

	/** Stores raw policy output, logical normalized command, and applied actuator arrays separately for telemetry & diagnostics. */
	virtual void StoreAgentActionTelemetry(
		int32 AgentId,
		const TArray<float>& RawActions,
		const TArray<float>& LogicalCommands,
		const TArray<float>& AppliedActuators,
		int32 NonFiniteCount,
		int32 ClampedCount)
	{
		(void)RawActions;
		(void)AppliedActuators;
		(void)NonFiniteCount;
		(void)ClampedCount;
		StoreAgentActionForObs(AgentId, LogicalCommands);
	}

	/** Optional hook to record observation vector and finite/clamp diagnostics for telemetry. */
	virtual void StoreAgentObservationTelemetry(
		int32 AgentId,
		const TArray<float>& Observation,
		int32 NonFiniteCount,
		int32 ClampedCount)
	{
		(void)AgentId;
		(void)Observation;
		(void)NonFiniteCount;
		(void)ClampedCount;
	}

	/**
	 * Training-only: when true, observation gatherers should use Out* instead of pawn commander state.
	 */
	virtual bool GetTrainingNavigationForObs(int32 AgentId, FVector& OutTargetWorld, FVector& OutLookAtWorld,
		bool& bOutExplicitLookAt, float& OutEpisodeSpeedLimitCmSec) const
	{
		(void)AgentId;
		OutTargetWorld = FVector::ZeroVector;
		OutLookAtWorld = FVector::ZeroVector;
		bOutExplicitLookAt = false;
		OutEpisodeSpeedLimitCmSec = 0.f;
		return false;
	}

	/**
	 * World-space velocity estimates (cm/s) of the navigation target and look-at point, measured by finite
	 * difference over one decision interval (identical method in training and gameplay). Teleports/BT
	 * reassignments read as zero velocity. Defaults to zero for implementers that do not track them.
	 */
	virtual void GetTargetVelocitiesForObs(int32 AgentId, FVector& OutTargetVelocity, FVector& OutLookAtVelocity) const
	{
		(void)AgentId;
		OutTargetVelocity = FVector::ZeroVector;
		OutLookAtVelocity = FVector::ZeroVector;
	}

	/** Training-only observation noise multiplier (0 = no noise). Gameplay must return 0. */
	virtual float GetObservationNoiseScaleForObs() const { return 0.f; }
};
