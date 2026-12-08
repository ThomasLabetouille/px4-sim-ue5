// Draws the vehicle at the pose computed by the host. Built from engine basic shapes: no asset needed.
#pragma once

#include "CoreMinimal.h"
#include "GameFramework/Pawn.h"
#include "DroneSimVehiclePawn.generated.h"

class UCameraComponent;
class USpringArmComponent;
class UStaticMeshComponent;

UENUM()
enum class EDroneSimCamera : uint8 { Chase, TopDown, GroundStation };

UCLASS()
class DRONESIMIG_API ADroneSimVehiclePawn : public APawn
{
	GENERATED_BODY()

public:
	ADroneSimVehiclePawn();
	virtual void Tick(float DeltaSeconds) override;
	void CycleCamera();
	EDroneSimCamera GetCameraMode() const { return CameraMode; }

protected:
	virtual void BeginPlay() override;

private:
	UStaticMeshComponent* AddShape(const TCHAR* Name, const TCHAR* Mesh, const FVector& Loc, const FVector& Scale,
	                               const FLinearColor& Color, bool bPlane, const FRotator& Rot = FRotator::ZeroRotator);
	void ApplyVehicleType(int32 Type);
	void DrawTrails() const;

	UPROPERTY(VisibleAnywhere) USceneComponent* Root;
	UPROPERTY(VisibleAnywhere) USceneComponent* Body;
	UPROPERTY(VisibleAnywhere) USpringArmComponent* SpringArm;
	UPROPERTY(VisibleAnywhere) UCameraComponent* Camera;
	UPROPERTY(VisibleAnywhere) UStaticMeshComponent* Ekf2Marker;

	UPROPERTY() TArray<UStaticMeshComponent*> QuadParts;
	UPROPERTY() TArray<UStaticMeshComponent*> PlaneParts;
	UPROPERTY() TArray<UStaticMeshComponent*> Rotors;
	UPROPERTY() UStaticMeshComponent* Propeller = nullptr;

	int32 CurrentType = -1;
	EDroneSimCamera CameraMode = EDroneSimCamera::Chase;
	TArray<float> RotorAngles;
};
