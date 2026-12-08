#include "DroneSimIgSubsystem.h"

#include "Common/UdpSocketBuilder.h"
#include "HAL/PlatformTime.h"
#include "IPAddress.h"
#include "Sockets.h"
#include "SocketSubsystem.h"

namespace
{
constexpr int32 kTrailMax = 3000;
}

void UDroneSimIgSubsystem::Initialize(FSubsystemCollectionBase& Collection)
{
	Super::Initialize(Collection);
	int32 Port = px4link::ig::kDefaultStatePort;
	FParse::Value(FCommandLine::Get(), TEXT("IgPort="), Port);
	RxSocket = FUdpSocketBuilder(TEXT("DroneSimIgRx"))
		.AsNonBlocking()
		.AsReusable()
		.BoundToPort(Port)
		.WithReceiveBufferSize(1 << 20)
		.Build();
	TxSocket = FUdpSocketBuilder(TEXT("DroneSimIgTx")).AsNonBlocking().Build();
	UE_LOG(LogTemp, Log, TEXT("DroneSimIG: listening for host state on UDP %d (%s)"), Port, RxSocket ? TEXT("ok") : TEXT("FAILED"));
}

void UDroneSimIgSubsystem::Deinitialize()
{
	ISocketSubsystem* Sockets = ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM);
	if (RxSocket) { RxSocket->Close(); Sockets->DestroySocket(RxSocket); RxSocket = nullptr; }
	if (TxSocket) { TxSocket->Close(); Sockets->DestroySocket(TxSocket); TxSocket = nullptr; }
	Super::Deinitialize();
}

FRotator UDroneSimIgSubsystem::QuatNedToRotator(const double Q[4])
{
	// Euler 3-2-1 from the NED quaternion. Yaw (north to east) and pitch (nose up) map directly to
	// Unreal; roll keeps its sign (right wing down) because the NED -> Unreal mirror flips handedness.
	const double W = Q[0], X = Q[1], Y = Q[2], Z = Q[3];
	const double SinP = FMath::Clamp(2.0 * (W * Y - Z * X), -1.0, 1.0);
	const double Pitch = FMath::Asin(SinP);
	const double Roll = FMath::Atan2(2.0 * (W * X + Y * Z), 1.0 - 2.0 * (X * X + Y * Y));
	const double Yaw = FMath::Atan2(2.0 * (W * Z + X * Y), 1.0 - 2.0 * (Y * Y + Z * Z));
	return FRotator(FMath::RadiansToDegrees(Pitch), FMath::RadiansToDegrees(Yaw), FMath::RadiansToDegrees(Roll));
}

void UDroneSimIgSubsystem::Tick(float DeltaTime)
{
	if (!RxSocket) return;
	uint8 Buffer[1024];
	int32 Read = 0;
	uint32 Pending = 0;
	bool bGot = false;
	px4link::ig::StatePacket P;
	while (RxSocket->HasPendingData(Pending) && RxSocket->Recv(Buffer, sizeof(Buffer), Read))
	{
		if (Read != sizeof(px4link::ig::StatePacket)) continue;
		FMemory::Memcpy(&P, Buffer, sizeof(P));
		if (P.magic != px4link::ig::kStateMagic || P.version != px4link::ig::kVersion) continue;
		bGot = true;
		++PacketsReceived;
		// Keep every packet in the trails, the latest one in the state.
		const FVector Truth = NedToUnrealCm(P.pos_ned);
		if (TruthTrail.Num() == 0 || FVector::DistSquared(TruthTrail.Last(), Truth) > 400.0) TruthTrail.Add(Truth);
		if (P.flags & px4link::ig::kEkf2Valid)
		{
			const FVector Est = NedToUnrealCm(P.ekf2_pos_ned);
			if (Ekf2Trail.Num() == 0 || FVector::DistSquared(Ekf2Trail.Last(), Est) > 400.0) Ekf2Trail.Add(Est);
		}
		if (TruthTrail.Num() > kTrailMax) TruthTrail.RemoveAt(0, TruthTrail.Num() - kTrailMax);
		if (Ekf2Trail.Num() > kTrailMax) Ekf2Trail.RemoveAt(0, Ekf2Trail.Num() - kTrailMax);
		// A host restart (time going backwards) clears the history.
		if (State.bValid && P.time_us * 1e-6 + 1.0 < State.TimeSeconds) { TruthTrail.Reset(); Ekf2Trail.Reset(); }

		State.bValid = true;
		State.TimeSeconds = P.time_us * 1e-6;
		State.VehicleType = P.vehicle_type;
		State.LocationCm = Truth;
		State.Rotation = QuatNedToRotator(P.q_nb);
		State.VelocityNed = FVector(P.vel_ned[0], P.vel_ned[1], P.vel_ned[2]);
		State.Ekf2LocationCm = NedToUnrealCm(P.ekf2_pos_ned);
		State.bEkf2Valid = (P.flags & px4link::ig::kEkf2Valid) != 0;
		State.Airspeed = P.airspeed;
		State.bArmed = (P.flags & px4link::ig::kArmed) != 0;
		State.bFrozen = (P.flags & px4link::ig::kFrozen) != 0;
		State.Actuators.SetNum(8);
		for (int32 i = 0; i < 8; ++i) State.Actuators[i] = P.actuators[i];
	}
	if (bGot) LastPacketWallTime = FPlatformTime::Seconds();
}

double UDroneSimIgSubsystem::SecondsSinceLastPacket() const
{
	return LastPacketWallTime < 0.0 ? 1e9 : FPlatformTime::Seconds() - LastPacketWallTime;
}

void UDroneSimIgSubsystem::SendCommand(px4link::ig::Command Command, double A0, double A1, double A2)
{
	if (!TxSocket) return;
	px4link::ig::CommandPacket C;
	C.command = static_cast<uint32>(Command);
	C.sequence = ++CommandSequence;
	C.args[0] = A0; C.args[1] = A1; C.args[2] = A2;
	ISocketSubsystem* Sockets = ISocketSubsystem::Get(PLATFORM_SOCKETSUBSYSTEM);
	TSharedRef<FInternetAddr> Addr = Sockets->CreateInternetAddr();
	bool bValidIp = false;
	FString Host = TEXT("127.0.0.1");
	FParse::Value(FCommandLine::Get(), TEXT("HostIp="), Host);
	Addr->SetIp(*Host, bValidIp);
	Addr->SetPort(px4link::ig::kDefaultCommandPort);
	int32 Sent = 0;
	TxSocket->SendTo(reinterpret_cast<const uint8*>(&C), sizeof(C), Sent, *Addr);
}
