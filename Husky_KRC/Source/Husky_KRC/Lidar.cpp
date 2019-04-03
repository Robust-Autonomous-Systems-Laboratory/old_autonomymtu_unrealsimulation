// Fill out your copyright notice in the Description page of Project Settings.

#include "Lidar.h"
#include "ConstructorHelpers.h"
#include "Components/StaticMeshComponent.h"
#include "Engine/World.h"
#include "Kismet/KismetMathLibrary.h"
#include "Kismet/KismetSystemLibrary.h"
#include "Materials/MaterialInstanceDynamic.h"
#include "EngineUtils.h"
#include "Engine/StaticMeshActor.h"


// Sets default values
ALidar::ALidar() : scanStartAngle(-179), scanEndAngle(179), verticalFOV(30.0), distance(30.0), numChannels(16), vertAngleOffset(0.0), hAnglePerSample(0.1), noiseSTDDev(0.03)
{
 	// Set this actor to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = false;
	// NOTE: Changed the above to false as we are now manually calling the Ray Cast method. Might want to turn this back on later.

	// Creates parent LiDAR component
	USceneComponent* lidarComponent = CreateDefaultSubobject<USceneComponent>(TEXT("LiDAR"));
	RootComponent = lidarComponent;

	// Creates the cylinder of the actual LiDAR sensors
	UStaticMeshComponent* cylinder = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Cylinder"));
    cylinder->SetupAttachment(RootComponent);
	// Setup Static Mesh
	static ConstructorHelpers::FObjectFinder<UStaticMesh> cylinderMesh(TEXT("StaticMesh'/Engine/BasicShapes/Cylinder.Cylinder'"));
	if (cylinderMesh.Succeeded()) {
		cylinder->SetStaticMesh(cylinderMesh.Object);
		// Turn off collision, otherwise the Husky becomes Airborne!
		cylinder->SetCollisionEnabled(ECollisionEnabled::NoCollision);
		cylinder->SetEnableGravity(false);
		//cylinder->SetSimulatePhysics(false);
		cylinder->SetCollisionResponseToChannel(ECollisionChannel::ECC_Visibility, ECollisionResponse::ECR_Ignore);
		cylinder->SetCollisionResponseToChannel(ECollisionChannel::ECC_Camera, ECollisionResponse::ECR_Ignore);
	}
	// Setup Material for Static Mesh
	static ConstructorHelpers::FObjectFinder<UMaterial> basicMaterial(TEXT("Material'/Engine/BasicShapes/BasicShapeMaterial.BasicShapeMaterial'"));
	if (basicMaterial.Succeeded()) {
		cylinder->SetMaterial(0, UMaterialInstanceDynamic::Create(basicMaterial.Object, cylinder));
	}
	cylinder->SetRelativeScale3D(FVector(0.25, 0.25, 0.25));
	

	// Creates the start trace arrow
	startTrace = CreateDefaultSubobject<UArrowComponent>(TEXT("Start Trace Location"));
	startTrace->SetupAttachment(RootComponent);
	startTrace->SetRelativeLocation(FVector(0.0, 0.0, 0.0));
	startTrace->SetHiddenInGame(true);

	// Creates the end trace arrow
	endTrace = CreateDefaultSubobject<UArrowComponent>(TEXT("End Trace Location"));
	endTrace->SetupAttachment(RootComponent);
	endTrace->SetRelativeLocation(FVector(0.0, 0.0, 0.0));
	endTrace->SetHiddenInGame(true);

	// RNGs for noise generation
	genx = std::ranlux24(rd());
	geny = std::ranlux24(rd());
	genz = std::ranlux24(rd());
}

// Called when the game starts or when spawned
void ALidar::BeginPlay()
{
	Super::BeginPlay();
	
	// Set the starting rotation
	startingRotation = RootComponent->RelativeRotation;
	
	// Just a sanity check....
	if(scanStartAngle > scanEndAngle){
		float temp = scanStartAngle;
		scanStartAngle = scanEndAngle;
		scanEndAngle = temp;
	}
	
	startingRotation.Yaw = scanStartAngle;


	// NOTE: This may no longer be needed, as it was only used for Printing/Spawning Particles.
	// FVector startingLocation = lidarComponent->GetComponentLocation();

	// Calculate the End Arrow offset
	FVector endTraceLocation = endTrace->RelativeLocation;
	endTraceLocation.X += (distance * 100); // NOTE: 100 was UU to Meters var from original Blueprint. We're looking into changing the editor as a whole into Meters to avoid this step.
	endTrace->AddLocalOffset(endTraceLocation, false, nullptr, ETeleportType::TeleportPhysics);

	// --- CALCULATING CHANNEL HEIGHT OFFSETS ---
	float channelAngle = verticalFOV / (numChannels - 1);
	float _vertAngle = channelAngle / 2.0;

	// Channels above the center
	for (int i = 1; i <= numChannels / 2; i++) {
		heightOffsets.Add(calculateHeight(i * channelAngle - _vertAngle + vertAngleOffset));
	}

	// Center channel
	heightOffsets.Add(calculateHeight(_vertAngle * -1 + vertAngleOffset));

	// Channels below the center
	for (int i = 1; i <= numChannels / 2 - 1; i++) {
		heightOffsets.Add(calculateHeight(i * channelAngle * -1 - _vertAngle + vertAngleOffset));
	}

	// Distribution for noise
	// Placed here so we can get the value from the editor, if it differs from the default
	noiseDist = std::normal_distribution<float>(0.0f, noiseSTDDev);

	// Add the parent of the LIDAR to the ignore list so the Line Traces ignore this actor
	toIgnore.Add(RootComponent->GetAttachParent()->GetOwner());

}

// We only need this function if we are in the editor
#if WITH_EDITOR
// Make sure we reset the distribution if we change the stddev
void ALidar::PostEditChangeProperty(struct FPropertyChangedEvent &Event) {
	if (Event.GetPropertyName() == GET_MEMBER_NAME_CHECKED(ALidar, noiseSTDDev)) {
		noiseDist = std::normal_distribution<float>(0.0f, noiseSTDDev);
	}
	Super::PostEditChangeProperty(Event);
}
#endif // WITH_EDITOR

// Called every frame
void ALidar::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);

	// NOTE: Might want to call doFullCast here later. For now, it will be called manually
}

void ALidar::doFullCast(TArray<float> &points, TArray<float> &perfectPoints, FTransform worldToMapTF,FTransform &mapToCurrentTF) {
	// Setup for our Ray Casts
	points.Empty(); // Start by making sure the points array is empty to start. (It should be, but can't hurt)
	perfectPoints.Empty();
	FRotator eachRot(0.0, hAnglePerSample, 0.0); // Constant rotator for rotating our LiDAR
	FHitResult result; // The result of our Line Trace will be stored here
	static FVector forwardNormal = FVector::ForwardVector.GetSafeNormal();

	// Move the points returned from LineTrace to be in our LIDAR frame
	FTransform tempT = RootComponent->GetAttachParent()->GetAttachParent()->GetComponentTransform();
	FTransform baseLinkTf = RootComponent->GetAttachParent()->GetAttachParent()->GetAttachParent()->GetComponentTransform();

	//x has the wrong sign.... Need to rotate about x by 180*
	//Try adding 180* rotation and negative z...
	FRotator xRot = FRotator(0,180,0);
	
	//tempT.GetRotation());
	FQuat temp = FQuat(FRotator(tempT.GetRotation().Rotator().Pitch,-tempT.GetRotation().Rotator().Yaw,-tempT.GetRotation().Rotator().Roll));
	FTransform baseLinkToVLP = FTransform(temp);
	//position good rotation not
	//FTransform baseLinkToVLP = FTransform((tempT*baseLinkTf.Inverse()).GetRotation());
	//mapToCurrentTF = baseLinkToVLP*FTransform(worldToMapTF.GetTranslation())*FTransform(tempT.GetTranslation());//*FTransform(worldToMapTF.GetTranslation())*baseLinkToVLP;	
	mapToCurrentTF = baseLinkToVLP*FTransform(worldToMapTF.TransformPosition(tempT.GetTranslation()));	
	// = FTransform(tformedPosition.GetRotation(),tformedPosition.GetTranslation(),FVector(1,1,1));//(UKismetMathLibrary::ComposeTransforms(worldToMapTF,tempT));
	//UE_LOG(LogTemp, Warning, TEXT("Name: %s"),*RootComponent->GetAttachParent()->GetAttachParent()->GetName());
	
	RootComponent->AddLocalRotation(eachRot); // Do the first one manually
	for (; RootComponent->RelativeRotation.Yaw < scanEndAngle; RootComponent->AddLocalRotation(eachRot)) {
		// Make the Ray Casts
		for (float offset : heightOffsets) {
			// NOTE: GetWorld()->LineTraceSingleByChannel also exists. Don't know the performance implications, just know we used Kismet in the orignal Blueprint because GetWorld() function didn't exist as a node
			UKismetSystemLibrary::LineTraceSingle(this, startTrace->GetComponentLocation(), endTrace->GetComponentLocation() + FVector(0.0, 0.0, offset), UEngineTypes::ConvertToTraceType(ECC_Visibility), false, toIgnore, EDrawDebugTrace::Type::None, result, true);
			if (!result.Location.Equals(FVector::ZeroVector)) { // Equals method has built-in delta for float comparisons
				FVector noise(noiseDist(genx), noiseDist(geny), noiseDist(genz));
				
				FVector localLoc = tempT.InverseTransformPosition(result.Location)/100;
				localLoc = localLoc.RotateAngleAxis(180.0f, forwardNormal) + noise;

				points.Add(localLoc.X);
				points.Add(localLoc.Y);
				points.Add(-localLoc.Z);
				
				// Now output point cloud in the map frame to produce a perfect point cloud.
				FVector idealPoints = worldToMapTF.TransformPosition(result.Location)/100;
				idealPoints = idealPoints.RotateAngleAxis(180.0f, forwardNormal) + noise;
				
				perfectPoints.Add(idealPoints.X);
				perfectPoints.Add(idealPoints.Y);
				perfectPoints.Add(-idealPoints.Z);
				
				// NOTE: Particles and Printing used to be here, in case we want that again.
			}
		}
	}

	// A full sweep has been done
	RootComponent->SetRelativeRotation(startingRotation);
}

// Small performance boost in startup when inlined
FORCEINLINE float ALidar::calculateHeight(float angle) {
	// DegTan is inlined to FMath::Tan with a degrees to radians conversion
	return UKismetMathLibrary::DegTan(angle) * distance * 100 ; // 100 was UU to Meters, see above for note.
	// Multiplying by scale used to be part of the above equation, but it was removed for now while we figure out the cm -> m in Unreal debacle.
}

