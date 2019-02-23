// Fill out your copyright notice in the Description page of Project Settings.

#include "Lidar.h"
#include "ConstructorHelpers.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/World.h"
#include "Kismet/KismetMathLibrary.h"
#include "Kismet/KismetSystemLibrary.h"


// Sets default values
ALidar::ALidar() : horizontalFOV(120.0), verticalFOV(30.0), distance(30.0), numChannels(16), vertAngleOffset(0.0), hAnglePerSample(0.1)
{
 	// Set this actor to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = true;

	// Creates parent LiDAR component
	lidarComponent = CreateDefaultSubobject<USceneComponent>(TEXT("LiDAR"));
	lidarComponent->SetupAttachment(RootComponent);

	// Creates the cylinder of the actual LiDAR sensors
	UStaticMeshComponent* cylinder = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Cylinder"));
	cylinder->SetupAttachment(lidarComponent);
	static ConstructorHelpers::FObjectFinder<UStaticMesh> cylinderMesh(TEXT("/Engine/BasicShapes/Cylinder.Cylinder"));
	if (cylinderMesh.Succeeded()) {
		cylinder->SetStaticMesh(cylinderMesh.Object);
		cylinder->SetRelativeScale3D(FVector(0.25, 0.25, 0.25));
	}

	// Creates the start trace arrow
	startTrace = CreateDefaultSubobject<UArrowComponent>(TEXT("Start Trace Location"));
	startTrace->SetupAttachment(lidarComponent);
	startTrace->SetRelativeLocation(FVector(55.0, 0.0, 0.0));

	// Creates the end trace arrow
	endTrace = CreateDefaultSubobject<UArrowComponent>(TEXT("End Trace Location"));
	endTrace->SetupAttachment(lidarComponent);
	endTrace->SetRelativeLocation(FVector(55.0, 0.0, 0.0));
}

// Called when the game starts or when spawned
void ALidar::BeginPlay()
{
	Super::BeginPlay();
	
	// Set the starting rotation
	startingRotation = lidarComponent->RelativeRotation;
	startingRotation.Yaw -= (horizontalFOV / 2.0);

	// TODO: This may no longer be needed, as it was only used for Printing/Spawning Particles
	FVector startingLocation = lidarComponent->GetComponentLocation();

	// Calculate the End Arrow offset
	FVector endTraceLocation = endTrace->RelativeLocation;
	endTraceLocation.X += (distance * 100); // 100 was UU to Meters. We're looking into changing the editor as a whole into Meters to avoid this step.
	endTrace->AddLocalOffset(endTraceLocation, false, nullptr, ETeleportType::TeleportPhysics);

	// --- CALCULATING CHANNEL HEIGHT OFFSETS ---
	float channelAngle = verticalFOV / (numChannels - 1);
	float _vertAngle = channelAngle / 2.0;

	// Channels above the center
	for (int i = 1; i <= numChannels / 2; i++) {
		heightOffsets.Add(this->calculateHeight(i * channelAngle - _vertAngle + vertAngleOffset));
	}

	// Center channel
	heightOffsets.Add(this->calculateHeight(_vertAngle * -1 + vertAngleOffset));

	// Channels below the center
	for (int i = 1; i <= numChannels / 2 - 1; i++) {
		heightOffsets.Add(this->calculateHeight(i * channelAngle * -1 - _vertAngle + vertAngleOffset));
	}
}

// Called every frame
void ALidar::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	for (int i = 0; i <= 800; i++) {
		// Start by rotating the Lidar
		lidarComponent->AddLocalRotation(FRotator(0.0, 0.0, hAnglePerSample));

		// If we've done a full sweep, reset to starting position
		if (lidarComponent->RelativeRotation.Yaw >= horizontalFOV / 2.0) {
			lidarComponent->SetRelativeRotation(startingRotation);
			// Printing Point Cloud would go here
			// Potentially instead exporting the data...somehow?
		}

		// Setup for our Ray Casts
		FHitResult result; // The result of our Line Trace will be stored here
		TArray<AActor*> toIgnore; // Need an empty list of ignored actors to give the Line Trace algorithm
		// Make the Ray Casts
		for (float offset : heightOffsets) {
			// GetWorld()->LineTraceSingleByChannel also exists. Don't know the performance implications, just know we used Kismet in the orignal Blueprint because GetWorld() function didn't exist as a node
			UKismetSystemLibrary::LineTraceSingle(GetWorld(), startTrace->GetComponentLocation(), endTrace->GetComponentLocation() + FVector(0.0, 0.0, offset), UEngineTypes::ConvertToTraceType(ECC_Visibility), false, toIgnore, EDrawDebugTrace::Type::None, result, true);
			if (result.Location.Equals(FVector::ZeroVector)) { // Equals method has tolerance for equals
				locations.Add(result.Location);
				// Particles and Printing used to be here, in case we want that again.
			}
		}
	}
}

// Probably static?
float ALidar::calculateHeight(float angle) {
	// TODO: Maybe use FMath? Don't know the performance difference, just going with what the original blueprint node used
	// NOTE: FMath uses Radians, not Degrees. I'm sure a function exists to do the conversion
	return UKismetMathLibrary::DegTan(angle) * distance * 100; // 100 was UU to Meters, see above for note.
	// Multiplying by scale used to be part of the above equation, but it was removed for now while we figure out the cm -> m in Unreal debacle.
}

