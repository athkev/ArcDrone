#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "DronePolicyEpisodeState.generated.h"

UINTERFACE(MinimalAPI, NotBlueprintable)
class UDronePolicyEpisodeState : public UInterface
{
	GENERATED_BODY()
};

/** Implemented by managers that drive UDroneInteractor so observation memory (prev action, prev velocity) matches training. */
class MYPROJECT_API IDronePolicyEpisodeState
{
	GENERATED_BODY()

public:
	virtual const TArray<float>& GetPreviousActionForObs(int32 AgentId) const = 0;
	virtual FVector GetPreviousVelocityForObs(int32 AgentId) const = 0;
	virtual float GetObservationDeltaTimeForObs() const = 0;
	virtual void StoreAgentActionForObs(int32 AgentId, const TArray<float>& Action) = 0;
	virtual float GetMaxAllowedSpeedForObs() const { return 2000.f; }
	/**
	 * Training-only: when true, observation gatherers should use Out* instead of pawn commander state.
	 * Default: not training — UDroneInteractor falls back to commander on ADronePawn.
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
};
