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
  : max_velocity_(5.0F), wheel_radius_(0.1651F), damping_(10.0F), drive_update_freq_(1.0F), engine_torque_(0.0F),
    rpm_(50.0F), current_gain_(20.0F), is_accelerating_(false), rpm_limit_(3000.0F), accel_factor_(100.0F),
    decel_factor_(100.0F), old_time_(0.0F), pos_std_dev_(0.03F), rot_std_dev_(0.03F),
    lidar_class_(ALidar::StaticClass()), ros_comm_class_(ARosActor::StaticClass()), linear_(ForceInit),
    angular_(ForceInit), linear_V_(ForceInit), angular_V_(ForceInit)
{
  // Set this pawn to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
  PrimaryActorTick.bCanEverTick = true;
  SetTickGroup(ETickingGroup::TG_PostPhysics);

  // The various Static Meshes that we use
  // NOTE: We may potentially want to load these Static Meshes in the editor and not in code.
  // Since we're not deploying as a game, it might be okay, but the Unreal Docs recommend not doing it this way.
  static ConstructorHelpers::FObjectFinder<UStaticMesh>
    base_link_mesh(TEXT("StaticMesh'/Game/Husky/Meshes/base_link.base_link'"));
  static ConstructorHelpers::FObjectFinder<UStaticMesh>
    top_chassis_mesh(TEXT("StaticMesh'/Game/Husky/Meshes/top_chassis.top_chassis'"));
  static ConstructorHelpers::FObjectFinder<UStaticMesh>
    wheel_mesh(TEXT("StaticMesh'/Game/Husky/Meshes/wheel.wheel'"));
  static ConstructorHelpers::FObjectFinder<UStaticMesh>
    bumper_mesh(TEXT("StaticMesh'/Game/Husky/Meshes/bumper.bumper'"));
  static ConstructorHelpers::FObjectFinder<UStaticMesh>
    top_plate_mesh(TEXT("StaticMesh'/Game/Husky/Meshes/top_plate.top_plate'"));
  static ConstructorHelpers::FObjectFinder<UStaticMesh>
    top_frame_mesh(TEXT("StaticMesh'/Game/Husky/Meshes/top_frame.top_frame'"));
  static ConstructorHelpers::FObjectFinder<UStaticMesh>
    vn100_mesh(TEXT("StaticMesh'/Game/Husky/Meshes/vn100.vn100'"));
  static ConstructorHelpers::FObjectFinder<UStaticMesh>
    vlp_mesh(TEXT("StaticMesh'/Game/Husky/Meshes/vlp.vlp'"));
  static ConstructorHelpers::FObjectFinder<UStaticMesh>
    emlid_mesh(TEXT("StaticMesh'/Game/Husky/Meshes/emlid.emlid'"));

  // --- THE COMPONENTS ---
  // Base Link will be our RootComponent
  // Call it RootComponent to avoid some bugs during construction.
  // UE automatically changes the name of the RootComponent later to RootComponent
  UStaticMeshComponent* base_link = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("RootComponent"));
  RootComponent = base_link;
  base_link->SetSimulatePhysics(true);
  base_link->SetCollisionProfileName(TEXT("BlockAll"));
  if (base_link_mesh.Succeeded())
  {
    base_link->SetStaticMesh(base_link_mesh.Object);
  }

  // Spring Arm with External Camera
  spring_arm_ = CreateDefaultSubobject<USpringArmComponent>(TEXT("Camera Spring Arm"));
  spring_arm_->SetupAttachment(RootComponent);
  spring_arm_->SetRelativeLocation(FVector(0.0F, 0.0F, 50.0F));
  spring_arm_->bUsePawnControlRotation = true;
  external_cam_ = CreateDefaultSubobject<UCameraComponent>(TEXT("External Camera"));
  external_cam_->SetupAttachment(spring_arm_);
  external_cam_->bUsePawnControlRotation = true;

  // Top Chassis
  top_chassis_ = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Top Chassis"));
  top_chassis_->SetupAttachment(RootComponent);
  top_chassis_->SetEnableGravity(false);
  if (top_chassis_mesh.Succeeded())
  {
    top_chassis_->SetStaticMesh(top_chassis_mesh.Object);
  }

  // Wheels!
  // These are all the same except for positions. Hence why we use a method.
  setupWheel(&wheel_FR_, &wheel_phys_FR_, TEXT("Wheel FR"), TEXT("Wheel Physics FR"), FVector( 25.6F,  28.54F, 3.282F),
    wheel_mesh.Object);
  setupWheel(&wheel_FL_, &wheel_phys_FL_, TEXT("Wheel FL"), TEXT("Wheel Physics FL"), FVector( 25.6F, -28.54F, 3.282F),
    wheel_mesh.Object);
  setupWheel(&wheel_RR_, &wheel_phys_RR_, TEXT("Wheel RR"), TEXT("Wheel Physics RR"), FVector(-25.6F,  28.54F, 3.282F),
    wheel_mesh.Object);
  setupWheel(&wheel_RL_, &wheel_phys_RL_, TEXT("Wheel RL"), TEXT("Wheel Physics RL"), FVector(-25.6F, -28.54F, 3.282F),
    wheel_mesh.Object);

  // Bumpers
  // There isn't as much here, so I'm just going to duplicate code
  front_bumper_ = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Front Bumper"));
  front_bumper_->SetupAttachment(RootComponent);
  front_bumper_->SetRelativeLocation(FVector(48.0F, 0.0F, 9.1F));
  front_bumper_->SetEnableGravity(false);
  if (bumper_mesh.Succeeded())
  {
    front_bumper_->SetStaticMesh(bumper_mesh.Object);
  }
  rear_bumper_ = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Rear Bumper"));
  rear_bumper_->SetupAttachment(RootComponent);
  rear_bumper_->SetRelativeLocationAndRotation(FVector(-48.0F, 0.0F, 9.1F), FRotator(180.0F, 0.0F, 0.0F));
  rear_bumper_->SetEnableGravity(false);
  if (bumper_mesh.Succeeded())
  {
    rear_bumper_->SetStaticMesh(bumper_mesh.Object);
  }

  // Top Plate
  top_plate_ = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Top Plate"));
  top_plate_->SetupAttachment(RootComponent);
  top_plate_->SetRelativeLocation(FVector(8.12F, 0.0F, 22.5F));
  top_plate_->SetEnableGravity(false);
  if (top_plate_mesh.Succeeded())
  {
    top_plate_->SetStaticMesh(top_plate_mesh.Object);
  }

  // Top Frame
  top_frame_ = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("Top Frame"));
  top_frame_->SetupAttachment(RootComponent);
  top_frame_->SetRelativeLocation(FVector(8.12F, 0.0F, 22.5F));
  top_frame_->GetBodyInstance()->SetMassOverride(5.0F);
  if (top_frame_mesh.Succeeded())
  {
    top_frame_->SetStaticMesh(top_frame_mesh.Object);
  }

  // Onboard Camera
  on_board_cam_ = CreateDefaultSubobject<UCameraComponent>(TEXT("Onbard Camera"));
  on_board_cam_->SetupAttachment(RootComponent);
  on_board_cam_->SetRelativeLocation(FVector(41.12F, 10.0F, 47.89F));
  on_board_cam_->SetRelativeScale3D(FVector(0.1F, 0.1F, 0.1F));

  // All our various data devices
  // vn100 (IMU)
  vn_100_ = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("vn100"));
  vn_100_->SetupAttachment(RootComponent);
  vn_100_->SetRelativeLocationAndRotation(FVector(13.2F, 0.0F, 37.42625F), FRotator(0.0F, 180.0F, 0.0F));
  vn_100_->SetEnableGravity(false);
  if (vn100_mesh.Succeeded())
  {
    vn_100_->SetStaticMesh(vn100_mesh.Object);
  }
  // NOTE: If/when we get a child class for this, attach it here.
  vn_ = CreateDefaultSubobject<UChildActorComponent>(TEXT("VN"));
  vn_->SetupAttachment(vn_100_);

  // vlp (Lidar)
  vlp_ = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("vlp"));
  vlp_->SetupAttachment(RootComponent);
  vlp_->SetRelativeLocationAndRotation(FVector(47.49F, 0.0F, 61.14F), FRotator(5.0F, 180.0F, 180.0F));
  vlp_->GetBodyInstance()->SetMassOverride(0.83F);
  if (vlp_mesh.Succeeded())
  {
    vlp_->SetStaticMesh(vlp_mesh.Object);
  }
  // The actual Lidar actor itself
  vlp_16_ = CreateDefaultSubobject<UChildActorComponent>(TEXT("VLP-16"));
  vlp_16_->SetupAttachment(vlp_);
  vlp_16_->SetChildActorClass(lidar_class_);
  vlp_16_->SetVisibility(false);

  // emlid (GPS)
  emlid_ = CreateDefaultSubobject<UStaticMeshComponent>(TEXT("emlid"));
  emlid_->SetupAttachment(RootComponent);
  emlid_->SetRelativeLocationAndRotation(FVector(-18.55F, 0.0F, 55.04F), FRotator(0.0F, 45.0F, 0.0F));
  emlid_->SetEnableGravity(false);
  if (emlid_mesh.Succeeded())
  {
    emlid_->SetStaticMesh(emlid_mesh.Object);
  }

  // ROS Comm Actor
  ros_comm_ = CreateDefaultSubobject<UChildActorComponent>(TEXT("ROSComm"));
  ros_comm_->SetupAttachment(RootComponent);
  ros_comm_->SetChildActorClass(ros_comm_class_);
  ros_comm_->SetVisibility(false);

  // Load in the Engine Torque Curve now for later use
  static ConstructorHelpers::FObjectFinder<UCurveFloat>
    engine_torque_curve_finder(TEXT("CurveFloat'/Game/Husky/Blueprints/engineTorqueCurve.engineTorqueCurve'"));
  if (engine_torque_curve_finder.Succeeded())
  {
    engine_torque_curve_ = engine_torque_curve_finder.Object;
  }
}

FORCEINLINE void AHusky::setupWheel(UStaticMeshComponent** wheel, UPhysicsConstraintComponent** phys, FName wheel_name,
  FName phys_name, FVector pos, UStaticMesh* mesh)
{
  // Wheel itself
  *wheel = CreateDefaultSubobject<UStaticMeshComponent>(wheel_name);
  (*wheel)->SetupAttachment(RootComponent);
  (*wheel)->SetRelativeLocation(pos);
  (*wheel)->SetSimulatePhysics(true);
  (*wheel)->GetBodyInstance()->SetMassOverride(1.8F);
  (*wheel)->SetEnableGravity(false);
  (*wheel)->SetCollisionProfileName(TEXT("BlockAll"));
  // The !! thing is what the Success() method does on the FObjectFinder does. So just do it here.
  if (!!mesh)
  {
    (*wheel)->SetStaticMesh(mesh);
  }

  // Physics Constraint
  *phys = CreateDefaultSubobject<UPhysicsConstraintComponent>(phys_name);
  (*phys)->SetupAttachment(RootComponent);
  // Using this instead of pos because idk, it feels more right.
  (*phys)->SetRelativeLocation((*wheel)->RelativeLocation);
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
void AHusky::BeginPlay()
{
  Super::BeginPlay();

  // Make sure that the external cam is the active camera
  if (!external_cam_->IsActive())
  {
    external_cam_->Activate();
  }
  if (on_board_cam_->IsActive())
  {
    on_board_cam_->Deactivate();
  }

  // Set Wheel Velocity Limits
  wheel_RL_->GetBodyInstance()->SetMaxAngularVelocityInRadians(max_velocity_ / wheel_radius_, false);
  wheel_RR_->GetBodyInstance()->SetMaxAngularVelocityInRadians(max_velocity_ / wheel_radius_, false);

  // Make sure the wheels slow down when no torque is applied
  wheel_FL_->SetAngularDamping(damping_);
  wheel_FR_->SetAngularDamping(damping_);
  wheel_RL_->SetAngularDamping(damping_);
  wheel_RR_->SetAngularDamping(damping_);

  // Save off the initial inverse transform for later use
  init_inv_trans_ = GetActorTransform().Inverse();

  // Create our timelines
  // These are events that we bind our functions that have our timeline logic in them.
  FOnTimelineEvent cmd_vel_timer, odom, clear_vars_timer;

  // The length of this timeline is the last keyframe (In our case, 0.2F)
  cmd_vel_.SetTimelineLengthMode(ETimelineLengthMode::TL_LastKeyFrame);
  cmd_vel_.SetLooping(true); // Loop!
  cmd_vel_timer.BindUFunction(this, TEXT("updateTorque")); // Bind this event to our updateTorque function
  // Place a keyframe at 0.2F, and when we hit it, fire on the cmd_vel_timer event
  cmd_vel_.AddEvent(0.2F, cmd_vel_timer);
  odom.BindUFunction(this, TEXT("handleOdomMsg")); // Bind this event to our handleOdomMsg function
  // Make 4 keyframes, 0.05F, 0.10F, 0.15F, 0.20F, and when we hit them, fire on the odom event
  for (int i = 1; i <= 4; i++)
  {
    cmd_vel_.AddEvent(0.05F * i, odom);
  }
  cmd_vel_.SetPlayRate(drive_update_freq_);
  cmd_vel_.Play();

  // We're going to have one keyframe at 0.5F, but we want the timeline length to be 1.0F
  clr_cmd_vel_.SetTimelineLength(1.0F);
  clear_vars_timer.BindUFunction(this, TEXT("clearTwstValues"));
  clr_cmd_vel_.AddEvent(0.5F, clear_vars_timer);

  // Bind our function to the Twist Message Dispatcher, so we get the twist messages.
  ((ARosActor*)ros_comm_->GetChildActor())->twist_msg_dispatcher_.AddDynamic(this, &AHusky::onTwist);
}

#if WITH_EDITOR
// Make sure things that get set in constructors/BeginPlay get updated if they're updated in the Editor.
// NOTE: I don't think we need to worry about BeginPlay, but I'm not 100% sure, so I have those vars here for now.
void AHusky::PostEditChangeProperty(struct FPropertyChangedEvent &Event)
{
  FName prop_name = Event.GetPropertyName();
  if (prop_name == GET_MEMBER_NAME_CHECKED(AHusky, max_velocity_) ||
    prop_name == GET_MEMBER_NAME_CHECKED(AHusky, wheel_radius_))
  {
    wheel_RL_->SetPhysicsMaxAngularVelocityInRadians(max_velocity_ / wheel_radius_);
    wheel_RR_->SetPhysicsMaxAngularVelocityInRadians(max_velocity_ / wheel_radius_);
  }
  else if (prop_name == GET_MEMBER_NAME_CHECKED(AHusky, damping_))
  {
    wheel_FL_->SetAngularDamping(damping_);
    wheel_FR_->SetAngularDamping(damping_);
    wheel_RL_->SetAngularDamping(damping_);
    wheel_RR_->SetAngularDamping(damping_);
  }
  else if (prop_name == GET_MEMBER_NAME_CHECKED(AHusky, drive_update_freq_))
  {
    cmd_vel_.SetPlayRate(drive_update_freq_);
  }
  else if (prop_name == GET_MEMBER_NAME_CHECKED(AHusky, lidar_class_))
  {
    vlp_16_->SetChildActorClass(lidar_class_);
    vlp_16_->DestroyChildActor();
    vlp_16_->CreateChildActor();
  }
  else if (prop_name == GET_MEMBER_NAME_CHECKED(AHusky, ros_comm_class_))
  {
    ros_comm_->SetChildActorClass(ros_comm_class_);
    ros_comm_->DestroyChildActor();
    ros_comm_->CreateChildActor();
  }

  Super::PostEditChangeProperty(Event);
}
#endif // WITH_EDITOR

// Called every frame
void AHusky::Tick(float DeltaTime)
{
  Super::Tick(DeltaTime);

  // Set the new engine torque
  if (engine_torque_curve_ != nullptr)
  {
    engine_torque_ = engine_torque_curve_->GetFloatValue(rpm_) * current_gain_;
  }
  
  // RPM Control
  if (is_accelerating_)
  {
    rpm_ = FMath::Min(rpm_limit_, rpm_ + accel_factor_ * DeltaTime);
  }
  else
  {
    rpm_ = FMath::Max(0.0F, rpm_ - decel_factor_ * DeltaTime);
  }

  // Feed the new dt to the timelines.
  cmd_vel_.TickTimeline(DeltaTime);
  clr_cmd_vel_.TickTimeline(DeltaTime);
}

void AHusky::updateTorque()
{
  FVector tmp = wheel_RR_->GetRightVector();
  wheel_FR_->AddTorqueInRadians(tmp * engine_torque_ * (linear_.X + angular_.Z), NAME_None, true);
  wheel_RR_->AddTorqueInRadians(tmp * engine_torque_ * (linear_.X + angular_.Z), NAME_None, true);
  tmp = wheel_RL_->GetRightVector();
  wheel_FL_->AddTorqueInRadians(tmp * engine_torque_ * (linear_.X - angular_.Z), NAME_None, true);
  wheel_RL_->AddTorqueInRadians(tmp * engine_torque_ * (linear_.X - angular_.Z), NAME_None, true);
}

void AHusky::handleOdomMsg()
{
  // Some static variables to save some memory
  static FRotator roll_half(0.0F, 0.0F, 180.0F);
  static FString odom_frame(TEXT("odom"));

  // Compute the new dt
  float cur_time = GetWorld()->GetRealTimeSeconds();
  float dt = cur_time - old_time_;
  old_time_ = cur_time;

  // Prepare the parameters for the messages
  // Vertical pipe is the Dot Product.
  float r = wheel_FR_->GetPhysicsAngularVelocityInRadians() | wheel_FR_->GetRightVector();
  float l = wheel_FL_->GetPhysicsAngularVelocityInRadians() | wheel_FL_->GetRightVector();
  float direction = FMath::Sign<float>(wheel_radius_ * (r + l) / 2.0F);

  // Position for Perfect Odom
  FVector perfect_pos = roll_half.RotateVector(init_inv_trans_.TransformPosition(GetActorLocation()) / 100.0F);
  perfect_pos.Z *= -1;
  // Position for Wheel Odom
  FVector position = perfect_pos + (FMath::VRand() * pos_std_dev_);

  // Orientation for Perfect Odom
  FRotator perfect_orientation = init_inv_trans_.TransformRotation(GetActorRotation().Quaternion()).Rotator();
  // Orientation for Wheel Odom
  FVector tmp = FMath::VRand() * rot_std_dev_;
  FRotator orientation = FQuat(perfect_orientation.Quaternion() *
    FRotator(tmp.Y, tmp.Z, tmp.X).Quaternion()).Rotator();

  // Actually send the messasges
  // First, cast the AActor to our AROS_actor
  ARosActor* ros_actor = dynamic_cast<ARosActor*>(ros_comm_->GetChildActor());
  // Make sure the cast worked.
  if (ros_actor != nullptr)
  {
    ros_actor->wheelOdomMsg(direction, position, orientation,
      dynamic_cast<UPrimitiveComponent*>(RootComponent)->GetPhysicsLinearVelocity() / 100.0F,
      FVector(0.0F, 0.0F, angular_V_.Z), dt, angular_V_, linear_V_, odom_frame, 0);
  }
}

// Called from a timeline
void AHusky::clearTwstValues()
{
  is_accelerating_ = false;
  linear_ = FVector::ZeroVector;
  angular_ = FVector::ZeroVector;
}

// Our Twist message listener.
// This is hooked-up in BeginPlay
void AHusky::onTwist(const FVector& linear, const FVector& angular)
{
  this->linear_ = linear;
  this->angular_ = angular;
  this->is_accelerating_ = true;
  clr_cmd_vel_.PlayFromStart(); // Start the timeline to clear these values after a little bit
}

// Called to bind functionality to input
void AHusky::SetupPlayerInputComponent(UInputComponent* PlayerInputComponent)
{
  Super::SetupPlayerInputComponent(PlayerInputComponent);

  PlayerInputComponent->BindKey(EKeys::MouseScrollDown, EInputEvent::IE_Pressed,  this, &AHusky::addLengthToSA);
  PlayerInputComponent->BindKey(EKeys::MouseScrollUp,   EInputEvent::IE_Pressed,  this, &AHusky::subLengthFromSA);
  PlayerInputComponent->BindKey(EKeys::Tab,             EInputEvent::IE_Released, this, &AHusky::toggleCamera);
}

// Callback functions for the above functions for keybindings
void AHusky::addLengthToSA()
{
  spring_arm_->TargetArmLength += 30.0F;
}

void AHusky::subLengthFromSA()
{
  spring_arm_->TargetArmLength -= 30.0F;
  // Make sure to clamp it at 0.
  // The engine might do this for us, but I just want to make 100% sure.
  if (spring_arm_->TargetArmLength < 0.0F)
  {
    spring_arm_->TargetArmLength = 0.0F;
  }
}

void AHusky::toggleCamera()
{
  external_cam_->SetActive(!external_cam_->IsActive());
  on_board_cam_->SetActive(!on_board_cam_->IsActive());
}

