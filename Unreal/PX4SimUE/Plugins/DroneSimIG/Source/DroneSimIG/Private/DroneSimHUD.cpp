#include "DroneSimHUD.h"

#include "DroneSimIgSubsystem.h"
#include "DroneSimVehiclePawn.h"
#include "Engine/Canvas.h"
#include "Engine/Engine.h"

void ADroneSimHUD::DrawHUD()
{
	Super::DrawHUD();
	const UDroneSimIgSubsystem* Ig = GetWorld()->GetSubsystem<UDroneSimIgSubsystem>();
	if (!Ig || !Canvas) return;
	const FDroneSimState& S = Ig->GetState();
	UFont* Font = GEngine->GetMediumFont();
	// Dark panel behind the text so that it stays readable against a bright sky.
	DrawRect(FLinearColor(0.f, 0.f, 0.f, 0.5f), 10.f, 10.f, 760.f, 150.f);
	float Y = 20.f;
	auto Line = [&](const FString& Text, const FLinearColor& C = FLinearColor::White) {
		DrawText(Text, C, 20.f, Y, Font, 1.0f);
		Y += 22.f;
	};
	const bool bLinked = Ig->SecondsSinceLastPacket() < 1.0;
	Line(bLinked ? TEXT("HOST LINK  OK") : TEXT("HOST LINK  waiting for simcore_px4_headless (UDP 5600)"),
	     bLinked ? FLinearColor(0.2f, 1.f, 0.3f) : FLinearColor(1.f, 0.4f, 0.2f));
	if (!S.bValid) return;
	const double Alt = S.LocationCm.Z / 100.0;
	const double Gs = FVector2D(S.VelocityNed.X, S.VelocityNed.Y).Size();
	Line(FString::Printf(TEXT("t %.1f s   %s   %s%s"), S.TimeSeconds, S.VehicleType == 1 ? TEXT("FIXED WING") : TEXT("MULTIROTOR"),
	                     S.bArmed ? TEXT("ARMED") : TEXT("disarmed"), S.bFrozen ? TEXT("   FROZEN") : TEXT("")));
	Line(FString::Printf(TEXT("alt %.1f m   ground speed %.1f m/s   airspeed %.1f m/s   climb %.1f m/s"), Alt, Gs, S.Airspeed, -S.VelocityNed.Z));
	if (S.bEkf2Valid)
	{
		const double Err = FVector::Dist(S.LocationCm, S.Ekf2LocationCm) / 100.0;
		Line(FString::Printf(TEXT("PX4 EKF2 gap %.2f m, telemetry delay included   (green: estimate, orange: truth)"), Err), FLinearColor(0.4f, 1.f, 0.4f));
	}
	Y += 10.f;
	Line(TEXT("Instructor:  F freeze/resume   G GNSS off/on   W gust 8 m/s on/off   C camera"), FLinearColor(0.8f, 0.8f, 0.8f));
}
