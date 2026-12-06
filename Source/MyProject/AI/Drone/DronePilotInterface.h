#pragma once

#include "CoreMinimal.h"
#include "UObject/Interface.h"
#include "DronePilotInterface.generated.h"

UINTERFACE(MinimalAPI)
class UDronePilotInterface : public UInterface
{
    GENERATED_BODY()
};

class MYPROJECT_API IDronePilotInterface
{
    GENERATED_BODY()

public:
    virtual void GetPilotTarget(FVector& OutLocation, bool& bHasLookAt, FVector& OutLookAt) const = 0;
    virtual void ResetPilot() = 0;
};