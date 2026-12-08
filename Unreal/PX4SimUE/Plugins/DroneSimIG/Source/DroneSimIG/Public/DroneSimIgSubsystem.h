// Receives the host state (UDP 5600) and sends instructor commands (UDP 5601).
// This subsystem only stores what the host computed: there is no physics on the IG side (SIM-IG-001).
#pragma once

#include "CoreMinimal.h"
#include "Subsystems/WorldSubsystem.h"
#include "px4link/ig_protocol.hpp"
#include "DroneSimIgSubsystem.generated.h"

class FSocket;

USTRUCT(BlueprintType)
struct FDroneSimState
{
	GENERATED_BODY()

	UPROPERTY(BlueprintReadOnly) bool bValid = false;
	UPROPERTY(BlueprintReadOnly) double TimeSeconds = 0.0;
	UPROPERTY(BlueprintReadOnly) int32 VehicleType = 0;        // 0 multirotor, 1 fixed wing
	UPROPERTY(BlueprintReadOnly) FVector LocationCm = FVector::ZeroVector;  // Unreal frame, from home
	UPROPERTY(BlueprintReadOnly) FRotator Rotation = FRotator::ZeroRotator;
	UPROPERTY(BlueprintReadOnly) FVector VelocityNed = FVector::ZeroVector; // m/s
	UPROPERTY(BlueprintReadOnly) FVector Ekf2LocationCm = FVector::ZeroVector;
	UPROPERTY(BlueprintReadOnly) bool bEkf2Valid = false;
	UPROPERTY(BlueprintReadOnly) double Airspeed = 0.0;
	UPROPERTY(BlueprintReadOnly) bool bArmed = false;
	UPROPERTY(BlueprintReadOnly) bool bFrozen = false;
	UPROPERTY(BlueprintReadOnly) TArray<float> Actuators;
};

UCLASS()
class DRONESIMIG_API UDroneSimIgSubsystem : public UTickableWorldSubsystem
{
	GENERATED_BODY()

public:
	virtual void Initialize(FSubsystemCollectionBase& Collection) override;
	virtual void Deinitialize() override;
	virtual void Tick(float DeltaTime) override;
	virtual TStatId GetStatId() const override { RETURN_QUICK_DECLARE_CYCLE_STAT(UDroneSimIgSubsystem, STATGROUP_Tickables); }

	const FDroneSimState& GetState() const { return State; }
	double SecondsSinceLastPacket() const;
	const TArray<FVector>& GetTruthTrail() const { return TruthTrail; }
	const TArray<FVector>& GetEkf2Trail() const { return Ekf2Trail; }
	int64 GetPacketsReceived() const { return PacketsReceived; }

	// Instructor station commands, sent to the host.
	void SendCommand(px4link::ig::Command Command, double A0 = 0.0, double A1 = 0.0, double A2 = 0.0);

	// Frame conventions in one place (same mapping as simcore::frames::nedToUnreal, ADR-0003).
	static FVector NedToUnrealCm(const double Ned[3]) { return FVector(100.0 * Ned[0], 100.0 * Ned[1], -100.0 * Ned[2]); }
	static FRotator QuatNedToRotator(const double Q[4]);

private:
	FSocket* RxSocket = nullptr;
	FSocket* TxSocket = nullptr;
	FDroneSimState State;
	TArray<FVector> TruthTrail, Ekf2Trail;
	double LastPacketWallTime = -1.0;
	int64 PacketsReceived = 0;
	uint32 CommandSequence = 0;
};
