/*
* Copyright (c) Michigan Technological University (MTU)
* All rights reserved.
* Part of the Automotive Research Center (ARC) project by MTU.
* This project is distributed under the MIT License.
* A copy should have been included with the source distribution.
* If not, you can obtain a copy at https://opensource.org/licenses/MIT
*/

#include "Husky.h"
#include "ConstructorHelpers.h"

// Sets default values
AHusky::AHusky()
	: maxVelocity(5.0F), wheelRadius(0.1651F), damping(10.0F), driveUpdateFreq(1.0F), engineTorque(0.0F), rpm(50.0F),
	  currentGain(20.0F), isAccelerating(false), rpmLimit(3000.0F), accelFactor(100.0F), decelFactor(100.0F), oldTime(0.0F),
	  posStdDev(0.03F), rotStdDev(0.03F), lidarClass(ALidar::StaticClass()), rosCommClass(AROS_actor::StaticClass()), linear(ForceInit),
	  angular(ForceInit), linearV(ForceInit), angularV(ForceInit)
{
 	// Set this pawn to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = true;
	SetTickGroup(ETickingGroup::TG_PostPhysics);

	// The various Static Meshes that we use
	// NOTE: We may potentially want to load these Static Meshes in the editor and not in code.
	// Since we're not deploying as a game, it might be okay, but the Unreal Docs recommend not doing it this way.
	static ConstructorHelpers::FObjectFinder<UStaticMesh>   baseLinkMesh(TEXT("StaticMesh'/Game/Husky/Meshes/base_link.base_link'"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh> topChassisMesh(TEXT("StaticMesh'/Game/Husky/Meshes/top_chassis.top_chassis'"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh>      wheelMesh(TEXT("StaticMesh'/Game/Husky/Meshes/wheel.wheel'"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh>     bumperMesh(TEXT("StaticMesh'/Game/Husky/Meshes/bumper.bumper'"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh>   topPlateMesh(TEXT("StaticMesh'/Game/Husky/Meshes/top_plate.top_plate'"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh>   topFrameMesh(TEXT("StaticMesh'/Game/Husky/Meshes/top_frame.top_frame'"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh>      vn100Mesh(TEXT("StaticMesh'/Game/Husky/Meshes/vn100.vn100'"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh>        vlpMesh(TEXT("StaticMesh'/Game/Husky/Meshes/vlp.vlp'"));
	static ConstructorHelpers::FObjectFinder<UStaticMesh>      emlidMesh(TEXT("StaticMesh'/Game/Husky/Meshes/emlid.emlid'"));

	// --- THE COMPONENTS ---
	// Base Link will be our RootComponent
	// Call it RootComponent to avoid some bugs during construction.
	// UE automatically changes the name of the RootComponent later to RootComponent
	UStaticMeshComponent* baseLink = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("RootComponent"));
	RootComponent = baseLink;
	baseLink->SetSimulatePhysics(true);
	baseLink->SetCollisionProfileName(TEXT("BlockAll"));
	if (baseLinkMesh.Succeeded()) {
		baseLink->SetStaticMesh(baseLinkMesh.Object);
	}

	// Spring Arm with External Camera
	springArm = CreateDefaultSubobject<USpringArmComponent>(TEXT("Camera Spring Arm"));
	springArm->SetupAttachment(RootComponent);
	springArm->SetRelativeLocation(FVector(0.0F, 0.0F, 50.0F));
	springArm->bUsePawnControlRotation = true;
	externalCam = CreateDefaultSubobject<UCameraComponent>(TEXT("External Camera"));
	externalCam->SetupAttachment(springArm);
	externalCam->bUsePawnControlRotation = true;

	// Top Chassis
	topChassis = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Top Chassis"));
	topChassis->SetupAttachment(RootComponent);
	topChassis->SetEnableGravity(false);
	if (topChassisMesh.Succeeded()) {
		topChassis->SetStaticMesh(topChassisMesh.Object);
	}

	// Wheels!
	// These are all the same except for positions. Hence why we use a method.
	setupWheel(&wheelFR, &wheelphysFR, TEXT("Wheel FR"), TEXT("Wheel Physics FR"), FVector( 25.6F,  28.54F, 3.282F), wheelMesh.Object);
	setupWheel(&wheelFL, &wheelphysFL, TEXT("Wheel FL"), TEXT("Wheel Physics FL"), FVector( 25.6F, -28.54F, 3.282F), wheelMesh.Object);
	setupWheel(&wheelRR, &wheelphysRR, TEXT("Wheel RR"), TEXT("Wheel Physics RR"), FVector(-25.6F,  28.54F, 3.282F), wheelMesh.Object);
	setupWheel(&wheelRL, &wheelphysRL, TEXT("Wheel RL"), TEXT("Wheel Physics RL"), FVector(-25.6F, -28.54F, 3.282F), wheelMesh.Object);

	// Bumpers
	// There isn't as much here, so I'm just going to duplicate code
	frontBumper = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Front Bumper"));
	frontBumper->SetupAttachment(RootComponent);
	frontBumper->SetRelativeLocation(FVector(48.0F, 0.0F, 9.1F));
	frontBumper->SetEnableGravity(false);
	if (bumperMesh.Succeeded()) {
		frontBumper->SetStaticMesh(bumperMesh.Object);
	}
	rearBumper = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Rear Bumper"));
	rearBumper->SetupAttachment(RootComponent);
	rearBumper->SetRelativeLocationAndRotation(FVector(-48.0F, 0.0F, 9.1F), FRotator(180.0F, 0.0F, 0.0F));
	rearBumper->SetEnableGravity(false);
	if (bumperMesh.Succeeded()) {
		rearBumper->SetStaticMesh(bumperMesh.Object);
	}

	// Top Plate
	topPlate = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Top Plate"));
	topPlate->SetupAttachment(RootComponent);
	topPlate->SetRelativeLocation(FVector(8.12F, 0.0F, 22.5F));
	topPlate->SetEnableGravity(false);
	if (topPlateMesh.Succeeded()) {
		topPlate->SetStaticMesh(topPlateMesh.Object);
	}

	// Top Frame
	topFrame = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Top Frame"));
	topFrame->SetupAttachment(RootComponent);
	topFrame->SetRelativeLocation(FVector(8.12F, 0.0F, 22.5F));
	topFrame->GetBodyInstance()->SetMassOverride(5.0F);
	if (topFrameMesh.Succeeded()) {
		topFrame->SetStaticMesh(topFrameMesh.Object);
	}

	// Onboard Camera
	onboardCam = CreateDefaultSubobject<UCameraComponent>(TEXT("Onbard Camera"));
	onboardCam->SetupAttachment(RootComponent);
	onboardCam->SetRelativeLocation(FVector(41.12F, 10.0F, 47.89F));
	onboardCam->SetRelativeScale3D(FVector(0.1F, 0.1F, 0.1F));

	// All our various data devices
	// vn100 (IMU)
	vn100 = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("vn100"));
	vn100->SetupAttachment(RootComponent);
	vn100->SetRelativeLocationAndRotation(FVector(13.2F, 0.0F, 37.42625F), FRotator(0.0F, 180.0F, 0.0F));
	vn100->SetEnableGravity(false);
	if (vn100Mesh.Succeeded()) {
		vn100->SetStaticMesh(vn100Mesh.Object);
	}
	// NOTE: If/when we get a child class for this, attach it here.
	vn = CreateDefaultSubobject<UChildActorComponent>(TEXT("VN"));
	vn->SetupAttachment(vn100);

	// vlp (Lidar)
	vlp = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("vlp"));
	vlp->SetupAttachment(RootComponent);
	vlp->SetRelativeLocationAndRotation(FVector(47.49F, 0.0F, 61.14F), FRotator(5.0F, 180.0F, 180.0F));
	vlp->GetBodyInstance()->SetMassOverride(0.83F);
	if (vlpMesh.Succeeded()) {
		vlp->SetStaticMesh(vlpMesh.Object);
	}
	// The actual Lidar actor itself
	vlp16 = CreateDefaultSubobject<UChildActorComponent>(TEXT("VLP-16"));
	vlp16->SetupAttachment(vlp);
	vlp16->SetChildActorClass(lidarClass);
	vlp16->SetVisibility(false);

	// emlid (GPS)
	emlid = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("emlid"));
	emlid->SetupAttachment(RootComponent);
	emlid->SetRelativeLocationAndRotation(FVector(-18.55F, 0.0F, 55.04F), FRotator(0.0F, 45.0F, 0.0F));
	emlid->SetEnableGravity(false);
	if (emlidMesh.Succeeded()) {
		emlid->SetStaticMesh(emlidMesh.Object);
	}

	// ROS Comm Actor
	rosComm = CreateDefaultSubobject<UChildActorComponent>(TEXT("ROSComm"));
	rosComm->SetupAttachment(RootComponent);
	rosComm->SetChildActorClass(rosCommClass);
	rosComm->SetVisibility(false);

	// Load in the Engine Torque Curve now for later use
	static ConstructorHelpers::FObjectFinder<UCurveFloat> engineTorqueCurveFinder(TEXT("CurveFloat'/Game/Husky/Blueprints/engineTorqueCurve.engineTorqueCurve'"));
	if (engineTorqueCurveFinder.Succeeded()) {
		engineTorqueCurve = engineTorqueCurveFinder.Object;
	}
}

FORCEINLINE void AHusky::setupWheel(UStaticMeshComponent** wheel, UPhysicsConstraintComponent** phys, FName wheelName, FName physName, FVector pos, UStaticMesh* mesh) {
	// Wheel itself
	*wheel = CreateDefaultSubobject<UStaticMeshComponent>(wheelName);
	(*wheel)->SetupAttachment(RootComponent);
	(*wheel)->SetRelativeLocation(pos);
	(*wheel)->SetSimulatePhysics(true);
	(*wheel)->GetBodyInstance()->SetMassOverride(1.8F);
	(*wheel)->SetEnableGravity(false);
	(*wheel)->SetCollisionProfileName(TEXT("BlockAll"));
	// The !! thing is what the Success() method does on the FObjectFinder does. So just do it here.
	if (!!mesh) {
		(*wheel)->SetStaticMesh(mesh);
	}

	// Physics Constraint
	*phys = CreateDefaultSubobject<UPhysicsConstraintComponent>(physName);
	(*phys)->SetupAttachment(RootComponent);
	(*phys)->SetRelativeLocation((*wheel)->RelativeLocation); // Using this instead of pos because idk, it feels more right.
	(*phys)->SetHiddenInGame(true);
	// We know that our RootComponent is a UStaticMeshComponent, which is a UPrimitiveComponent.
	(*phys)->SetConstrainedComponents(dynamic_cast<UPrimitiveComponent*>(RootComponent), NAME_None, *wheel, NAME_None);
	(*phys)->SetDisableCollision(true);
	(*phys)->ConstraintInstance.ProfileInstance.ProjectionLinearTolerance = 0.2F;
	(*phys)->ConstraintInstance.ProfileInstance.ProjectionAngularTolerance = 0.0F;
	(*phys)->SetAngularSwing1Limit(EAngularConstraintMotion::ACM_Locked, 45.0F);
	(*phys)->SetAngularTwistLimit(EAngularConstraintMotion::ACM_Locked, 45.0F);
}

// Called when the game starts or when spawned
void AHusky::BeginPlay() {
	Super::BeginPlay();

	// Make sure that the external cam is the active camera
	if (!externalCam->IsActive()) {
		externalCam->Activate();
	}
	if (onboardCam->IsActive()) {
		onboardCam->Deactivate();
	}

	// Set Wheel Velocity Limits
	wheelRL->GetBodyInstance()->SetMaxAngularVelocityInRadians(maxVelocity / wheelRadius, false);
	wheelRR->GetBodyInstance()->SetMaxAngularVelocityInRadians(maxVelocity / wheelRadius, false);

	// Make sure the wheels slow down when no torque is applied
	wheelFL->SetAngularDamping(damping);
	wheelFR->SetAngularDamping(damping);
	wheelRL->SetAngularDamping(damping);
	wheelRR->SetAngularDamping(damping);

	// Save off the initial inverse transform for later use
	initialInverseTransform = GetActorTransform().Inverse();

	// Create our timelines
	// These are events that we bind our functions that have our timeline logic in them.
	FOnTimelineEvent cmd_vel_timer, odom, clear_vars_timer;

	cmd_vel.SetTimelineLengthMode(ETimelineLengthMode::TL_LastKeyFrame); // The length of this timeline is the last keyframe (In our case, 0.2F)
	cmd_vel.SetLooping(true); // Loop!
	cmd_vel_timer.BindUFunction(this, TEXT("updateTorque")); // Bind this event to our updateTorque function
	cmd_vel.AddEvent(0.2F, cmd_vel_timer); // Place a keyframe at 0.2F, and when we hit it, fire on the cmd_vel_timer event
	odom.BindUFunction(this, TEXT("handleOdomMsg")); // Bind this event to our handleOdomMsg function
	// Make 4 keyframes, 0.05F, 0.10F, 0.15F, 0.20F, and when we hit them, fire on the odom event
	for (int i = 1; i <= 4; i++) {
		cmd_vel.AddEvent(0.05F * i, odom);
	}
	cmd_vel.SetPlayRate(driveUpdateFreq);
	cmd_vel.Play();

	// We're going to have one keyframe at 0.5F, but we want the timeline length to be 1.0F
	clr_cmd_vel.SetTimelineLength(1.0F);
	clear_vars_timer.BindUFunction(this, TEXT("clearTwstValues"));
	clr_cmd_vel.AddEvent(0.5F, clear_vars_timer);

	// Bind our function to the Twist Message Dispatcher, so we get the twist messages.
	((AROS_actor*)rosComm->GetChildActor())->twistMsgDispatcher.AddDynamic(this, &AHusky::onTwist);
}

#if WITH_EDITOR
// Make sure things that get set in constructors/BeginPlay get updated if they're updated in the Editor.
// NOTE: I don't think we need to worry about BeginPlay, but I'm not 100% sure, so I have those vars here for now.
void AHusky::PostEditChangeProperty(struct FPropertyChangedEvent &Event) {
	FName propName = Event.GetPropertyName();
	if (propName == GET_MEMBER_NAME_CHECKED(AHusky, maxVelocity) || propName == GET_MEMBER_NAME_CHECKED(AHusky, wheelRadius)) {
		wheelRL->SetPhysicsMaxAngularVelocityInRadians(maxVelocity / wheelRadius);
		wheelRR->SetPhysicsMaxAngularVelocityInRadians(maxVelocity / wheelRadius);
	} else if (propName == GET_MEMBER_NAME_CHECKED(AHusky, damping)) {
		wheelFL->SetAngularDamping(damping);
		wheelFR->SetAngularDamping(damping);
		wheelRL->SetAngularDamping(damping);
		wheelRR->SetAngularDamping(damping);
	} else if (propName == GET_MEMBER_NAME_CHECKED(AHusky, driveUpdateFreq)) {
		cmd_vel.SetPlayRate(driveUpdateFreq);
	} else if (propName == GET_MEMBER_NAME_CHECKED(AHusky, lidarClass)) {
		vlp16->SetChildActorClass(lidarClass);
		vlp16->DestroyChildActor();
		vlp16->CreateChildActor();
	} else if (propName == GET_MEMBER_NAME_CHECKED(AHusky, rosCommClass)) {
		rosComm->SetChildActorClass(rosCommClass);
		rosComm->DestroyChildActor();
		rosComm->CreateChildActor();
	}

	Super::PostEditChangeProperty(Event);
}
#endif // WITH_EDITOR

// Called every frame
void AHusky::Tick(float DeltaTime) {
	Super::Tick(DeltaTime);

	// Set the new engine torque
	if (engineTorqueCurve != nullptr) {
		engineTorque = engineTorqueCurve->GetFloatValue(rpm) * currentGain;
	}
	
	// RPM Control
	if (isAccelerating) {
		rpm = FMath::Min(rpmLimit, rpm + accelFactor * DeltaTime);
	} else {
		rpm = FMath::Max(0.0F, rpm - decelFactor * DeltaTime);
	}

	// Feed the new dt to the timelines.
	cmd_vel.TickTimeline(DeltaTime);
	clr_cmd_vel.TickTimeline(DeltaTime);
}

void AHusky::updateTorque() {
	FVector tmp = wheelRR->GetRightVector();
	wheelFR->AddTorqueInRadians(tmp * engineTorque * (linear.X + angular.Z), NAME_None, true);
	wheelRR->AddTorqueInRadians(tmp * engineTorque * (linear.X + angular.Z), NAME_None, true);
	tmp = wheelRL->GetRightVector();
	wheelFL->AddTorqueInRadians(tmp * engineTorque * (linear.X - angular.Z), NAME_None, true);
	wheelRL->AddTorqueInRadians(tmp * engineTorque * (linear.X - angular.Z), NAME_None, true);
}

void AHusky::handleOdomMsg() {
	// Some static variables to save some memory
	static FRotator rollHalf(0.0F, 0.0F, 180.0F);
	static FString odom_frame(TEXT("odom"));

	// Compute the new dt
	float curTime = GetWorld()->GetRealTimeSeconds();
	float dt = curTime - oldTime;
	oldTime = curTime;

	// Prepare the parameters for the messages
	// Vertical pipe is the Dot Product.
	float r = wheelFR->GetPhysicsAngularVelocityInRadians() | wheelFR->GetRightVector();
	float l = wheelFL->GetPhysicsAngularVelocityInRadians() | wheelFL->GetRightVector();
	float direction = FMath::Sign<float>(wheelRadius * (r + l) / 2.0F);

	// Position for Perfect Odom
	FVector perfectPos = rollHalf.RotateVector(initialInverseTransform.TransformPosition(GetActorLocation()) / 100.0F);
	perfectPos.Z *= -1;
	// Position for Wheel Odom
	FVector position = perfectPos + (FMath::VRand() * posStdDev);

	// Orientation for Perfect Odom
	FRotator perfectOrientation = initialInverseTransform.TransformRotation(GetActorRotation().Quaternion()).Rotator();
	// Orientation for Wheel Odom
	FVector tmp = FMath::VRand() * rotStdDev;
	FRotator orientation = FQuat(perfectOrientation.Quaternion() * FRotator(tmp.Y, tmp.Z, tmp.X).Quaternion()).Rotator();

	// Actually send the messasges
	// First, cast the AActor to our AROS_actor
	AROS_actor* rosA = dynamic_cast<AROS_actor*>(rosComm->GetChildActor());
	// Make sure the cast worked.
	if (rosA != nullptr) {
		rosA->wheelOdomMsg(direction, position, orientation, dynamic_cast<UPrimitiveComponent*>(RootComponent)->GetPhysicsLinearVelocity() / 100.0F, FVector(0.0F, 0.0F, angularV.Z), dt, angularV, linearV, odom_frame, 0);
		rosA->perfectOdomMsg(perfectPos, perfectOrientation, FVector::ZeroVector, FVector::ZeroVector, odom_frame, 0);
	}
}

// Called from a timeline
void AHusky::clearTwstValues() {
	isAccelerating = false;
	linear = FVector::ZeroVector;
	angular = FVector::ZeroVector;
}

// Our Twist message listener.
// This is hooked-up in BeginPlay
void AHusky::onTwist(const FVector& linear, const FVector& angular) {
	this->linear = linear;
	this->angular = angular;
	this->isAccelerating = true;
	clr_cmd_vel.PlayFromStart(); // Start the timeline to clear these values after a little bit
}

// Called to bind functionality to input
void AHusky::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent) {
	Super::SetupPlayerInputComponent(PlayerInputComponent);

	PlayerInputComponent->BindKey(EKeys::MouseScrollDown, EInputEvent::IE_Pressed,  this, &AHusky::addLengthToSA);
	PlayerInputComponent->BindKey(EKeys::MouseScrollUp,   EInputEvent::IE_Pressed,  this, &AHusky::subLengthFromSA);
	PlayerInputComponent->BindKey(EKeys::Tab,             EInputEvent::IE_Released, this, &AHusky::toggleCamera);
}

// Callback functions for the above functions for keybindings
void AHusky::addLengthToSA() {
	springArm->TargetArmLength += 30.0F;
}

void AHusky::subLengthFromSA() {
	springArm->TargetArmLength -= 30.0F;
	// Make sure to clamp it at 0.
	// The engine might do this for us, but I just want to make 100% sure.
	if (springArm->TargetArmLength < 0.0F) {
		springArm->TargetArmLength = 0.0F;
	}
}

void AHusky::toggleCamera() {
	externalCam->SetActive(!externalCam->IsActive());
	onboardCam->SetActive(!onboardCam->IsActive());
}

