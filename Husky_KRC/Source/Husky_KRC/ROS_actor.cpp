// Fill out your copyright notice in the Description page of Project Settings.

// ROS Includes
#include "ROS_actor.h"


#include "Clock.h"
#include "ROSIntegration/Classes/RI/Topic.h"
#include "ROSIntegration/Classes/ROSIntegrationGameInstance.h"
#include "ROSIntegration/Public/std_msgs/String.h"
#include "ROSIntegration/Public/rosgraph_msgs/Clock.h"
#include "ROSIntegration/Public/sensor_msgs/PointCloud2.h"
#include "ROSIntegration/Public/geometry_msgs/Twist.h"
#include "ROSIntegration/Public/geometry_msgs/Vector3.h"
#include "ROSIntegration/Public/nav_msgs/Odometry.h"
#include "ROSIntegration/Public/sensor_msgs/Imu.h"
#include "ROSIntegration/Public/tf2_msgs/TFMessage.h"



static FROSTime originalTime;

// Sets default values
AROS_actor::AROS_actor() : 
imuPubTopicName(FString(TEXT("/imu/data"))),
ptcld2PubName(FString(TEXT("/velodyne_points"))),
ptcld2SecondPubName(FString(TEXT("/perfect/pointCloud"))),
gpsPubName(FString(TEXT("/odometry/gps"))),
wheelPubName(FString(TEXT("/husky_velocity_controller/odom"))),
twistSubTopicName(FString(TEXT("/cmd_vel"))),
tf2PubTopicName("/tf"),
oldPosition(FVector(0,0,0)),
oldOrientation(FRotator(0,0,0))

{
 	// Set this actor to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = true;

}

// Called when the game starts or when spawned
void AROS_actor::BeginPlay()
{
	Super::BeginPlay();
	FROSTime originalTime = FROSTime::Now();
	
	// Make sure our system clock keeps clicking along
	FROSTime::SetUseSimTime(false);
	FWorldDelegates::OnWorldTickStart.AddUObject(this, &AROS_actor::OnWorldTickStart);
	
	// Get the ROS game instance
	UROSIntegrationGameInstance* rosinst = Cast<UROSIntegrationGameInstance>(GetGameInstance());
	// Setup the topic
	ClockTopic = NewObject<UTopic>(UTopic::StaticClass());
	PtCld2Topic = NewObject<UTopic>(UTopic::StaticClass());
	PtCld2SecondTopic = NewObject<UTopic>(UTopic::StaticClass());
	ImuTopic = NewObject<UTopic>(UTopic::StaticClass());
	Tf2Topic = NewObject<UTopic>(UTopic::StaticClass());
	GpsTopic = NewObject<UTopic>(UTopic::StaticClass());
	WheelOdomTopic = NewObject<UTopic>(UTopic::StaticClass());
	PerfectOdomTopic = NewObject<UTopic>(UTopic::StaticClass());
	
	// Initialize all of the Topics
	ClockTopic->Init(rosinst->ROSIntegrationCore, FString(TEXT("/clock")), FString(TEXT("rosgraph_msgs/Clock")), 3);
	PtCld2Topic->Init(rosinst->ROSIntegrationCore, ptcld2PubName, TEXT("sensor_msgs/PointCloud2"), 1);
	PtCld2SecondTopic->Init(rosinst->ROSIntegrationCore, ptcld2SecondPubName, TEXT("sensor_msgs/PointCloud2"), 1);
	ImuTopic->Init(rosinst->ROSIntegrationCore, imuPubTopicName, TEXT("sensor_msgs/Imu"), 1);
	Tf2Topic->Init(rosinst->ROSIntegrationCore, tf2PubTopicName, TEXT("tf2_msgs/TFMessage"), 1);
	GpsTopic->Init(rosinst->ROSIntegrationCore, gpsPubName, TEXT("nav_msgs/Odometry"), 1);
	WheelOdomTopic->Init(rosinst->ROSIntegrationCore, wheelPubName, TEXT("nav_msgs/Odometry"), 1);
	PerfectOdomTopic->Init(rosinst->ROSIntegrationCore, TEXT("/perfect/odom"), TEXT("nav_msgs/Odometry"), 1);

	// Advertise our publishers (Optional)
	ClockTopic->Advertise();
	PtCld2Topic->Advertise();
	PtCld2SecondTopic->Advertise();
	ImuTopic->Advertise();
	Tf2Topic->Advertise();
	GpsTopic->Advertise();
	WheelOdomTopic->Advertise();
	PerfectOdomTopic->Advertise();
}

// Called every frame
void AROS_actor::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	// Publish ROS clock
	//rosTimeOutput();
	
}

// Tick to make sure our clock topic is kept published and up to date
void AROS_actor::OnWorldTickStart(ELevelTick TickType, float DeltaTime)
{
		FROSTime now = FROSTime::Now();

		// send /clock topic to let everyone know what time it is...
		TSharedPtr<ROSMessages::rosgraph_msgs::Clock> ClockMessage(new ROSMessages::rosgraph_msgs::Clock(now));
		ClockTopic->Publish(ClockMessage);
}

		
// Activate our String Subscriber Function
void AROS_actor::twistMsgSub(){
	
	UROSIntegrationGameInstance* rosinst = Cast<UROSIntegrationGameInstance>(GetGameInstance());
	TwistTopic = NewObject<UTopic>(UTopic::StaticClass());
	TwistTopic->Init(rosinst->ROSIntegrationCore, twistSubTopicName, TEXT("geometry_msgs/Twist"),5);
	
	// Create a std::function callback object
	std::function<void(TSharedPtr<FROSBaseMsg>)> TwistCallback = [&](TSharedPtr<FROSBaseMsg> msg) -> void
	{
		auto Concrete = StaticCastSharedPtr<ROSMessages::geometry_msgs::Twist>(msg);
		if (Concrete.IsValid())
		{
			//Unload the data
			FVector linear = FVector((*Concrete).linear.x,(*Concrete).linear.y,(*Concrete).linear.z);
			FVector angular = FVector((*Concrete).angular.x,(*Concrete).angular.y,(*Concrete).angular.z);
			
			OnTwistMessage(linear, angular);
		}
		return;
	};
	
	// Subscribe to the topic
    TwistTopic->Subscribe(TwistCallback);
}

// TF2 message Publisher
void AROS_actor::tf2Msg(FTransform ptCldTransform, FString frame_id, int msgSeq)
{
	// Create an instance of our TF2 message
	TSharedPtr<ROSMessages::tf2_msgs::TFMessage> tf2Message(new ROSMessages::tf2_msgs::TFMessage());
	TSharedPtr<ROSMessages::geometry_msgs::TransformStamped> tf2StampMessage(new ROSMessages::geometry_msgs::TransformStamped());
	
	//-------------------Message header creation and population-----------//
	UTopic *TfTopic = NewObject<UTopic>(UTopic::StaticClass());
	UROSIntegrationGameInstance* rosinst = Cast<UROSIntegrationGameInstance>(GetGameInstance());
	TfTopic->Init(rosinst->ROSIntegrationCore, TEXT("Junk"), TEXT("geometry_msgs/TransformStamped"), 1);
	
	// Header(uint32 seq, FROSTime time, FString frame_id)
	tf2StampMessage->header = ROSMessages::std_msgs::Header((uint32)msgSeq, FROSTime::Now(), frame_id);
	tf2StampMessage->child_frame_id = FString("perfectPointCloudTransform");
	static FVector forwardNormal = FVector::ForwardVector.GetSafeNormal();
	FVector tf = ptCldTransform.GetTranslation().RotateAngleAxis(180.0f, forwardNormal)/100;
	tf2StampMessage->transform.translation = ROSMessages::geometry_msgs::Vector3(tf.X,tf.Y,-tf.Z);
	// Flip rotation to ENU
	FQuat temp = FQuat(ptCldTransform.GetRotation().Y,ptCldTransform.GetRotation().X,-ptCldTransform.GetRotation().Z,ptCldTransform.GetRotation().W);
	tf2StampMessage->transform.rotation = ROSMessages::geometry_msgs::Quaternion(temp);
	
    tf2Message->transforms.Add(*tf2StampMessage);
	
	Tf2Topic->Publish(tf2Message);
	
}

// IMU message function
void AROS_actor::imuMsg(const FVector &accel, const FVector &angular, const FRotator &orient, FString frame_id, int msgSeq)
{
	// Create an instance of our Imu message
	TSharedPtr<ROSMessages::sensor_msgs::Imu> imuMessage(new ROSMessages::sensor_msgs::Imu());
	
	//-------------------Message header creation and population-----------//

	// Header(uint32 seq, FROSTime time, FString frame_id)
	imuMessage->header = ROSMessages::std_msgs::Header((uint32)msgSeq, FROSTime::Now(), frame_id);
	
	// Orientation needs converted to ENU
	float x = orient.Quaternion().Y;
	float y = orient.Quaternion().X;
	float z = -orient.Quaternion().Z;
	float w = orient.Quaternion().W;
		
	// Populate the message
	imuMessage->orientation = ROSMessages::geometry_msgs::Quaternion(x,y,z,w);
	imuMessage->angular_velocity = ROSMessages::geometry_msgs::Vector3(angular);
	imuMessage->linear_acceleration = ROSMessages::geometry_msgs::Vector3(accel);
	
	//UE_LOG(LogROS, Warning, TEXT("R: %f P: %f Y: %f"),orient.Roll, orient.Pitch, orient.Yaw);
	
	// Set up the covariances	
	double covariance[9] = {0.03, 0.0, 0.0, 0.0, 0.03, 0.0, 0.0, 0.0, 0.03};
	imuMessage->orientation_covariance = TArray<double>(covariance, 9);
	imuMessage->angular_velocity_covariance = TArray<double>(covariance, 9);
	imuMessage->linear_acceleration_covariance = TArray<double>(covariance, 9);
	
	ImuTopic->Publish(imuMessage);
	
}

// GPS odometry message function
void AROS_actor::gpsOdomMsg(const FVector &position, FString frame_id, int msgSeq)
{

	// Create an instance of our gps Odom message
	TSharedPtr<ROSMessages::nav_msgs::Odometry> gpsOdomMessage(new ROSMessages::nav_msgs::Odometry());
	
	//-------------------Message header creation and population-----------//
	
	// Header(uint32 seq, FROSTime time, FString frame_id)
	gpsOdomMessage->header = ROSMessages::std_msgs::Header((uint32)msgSeq, FROSTime::Now(), frame_id);
	
	// No child frame
	//gpsOdomMessage->child_frame_id = '';
	
	// Create a pose instance
	TSharedPtr<ROSMessages::geometry_msgs::PoseWithCovariance> poseWCov(new ROSMessages::geometry_msgs::PoseWithCovariance());
	TSharedPtr<ROSMessages::geometry_msgs::Pose> pose(new ROSMessages::geometry_msgs::Pose());
	TSharedPtr<ROSMessages::geometry_msgs::Point> point(new ROSMessages::geometry_msgs::Point());
	TSharedPtr<ROSMessages::geometry_msgs::TwistWithCovariance> twistWCov(new ROSMessages::geometry_msgs::TwistWithCovariance());
	point->x = position.X;//x
	point->y = position.Y;//y
	point->z = position.Z;//z
	pose->position = *point;
	poseWCov->pose = *pose;
	
	
	// Set up the covariances	
	double covariance[36] = {0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.5, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.01};
	poseWCov->covariance = TArray<double>(covariance, 36);
	twistWCov->covariance = TArray<double>(covariance, 36);
	
	// Populate the Odom message
	gpsOdomMessage->pose = *poseWCov;
	gpsOdomMessage->twist = *twistWCov;
	

	GpsTopic->Publish(gpsOdomMessage);
}

// Wheel odometry message function
void AROS_actor::wheelOdomMsg(const float direction, const FVector &position, const FRotator &orientation, const FVector &linearT, const FVector &angularT, const float &dt, FVector &angularV, FVector &linearV, FString frame_id, int msgSeq)
{

	// Create an instance of our wheel Odom message
	TSharedPtr<ROSMessages::nav_msgs::Odometry> wheelOdomMessage(new ROSMessages::nav_msgs::Odometry());
	
	//-------------------Message header creation and population-----------//
	
	// Header(uint32 seq, FROSTime time, FString frame_id)
	wheelOdomMessage->header = ROSMessages::std_msgs::Header((uint32)msgSeq, FROSTime::Now(), frame_id);
	
	// No child frame
	//wheelOdomMessage->child_frame_id = '';
	
	// Create a pose instance
	TSharedPtr<ROSMessages::geometry_msgs::PoseWithCovariance> poseWCov(new ROSMessages::geometry_msgs::PoseWithCovariance());
	TSharedPtr<ROSMessages::geometry_msgs::Pose> pose(new ROSMessages::geometry_msgs::Pose());
	TSharedPtr<ROSMessages::geometry_msgs::TwistWithCovariance> twistWCov(new ROSMessages::geometry_msgs::TwistWithCovariance());
	
	// Populating our Pose portion of Odom
	pose->position = ROSMessages::geometry_msgs::Point(position.X,position.Y,position.Z);
	
	// Orientation needs converted to ENU
	float x = orientation.Quaternion().Y;
	float y = orientation.Quaternion().X;
	float z = -orientation.Quaternion().Z;
	float w = orientation.Quaternion().W;
	
	pose->orientation = ROSMessages::geometry_msgs::Quaternion(x,y,z,w);
	poseWCov->pose = *pose;
	
	// Populating our Twist portion of Odom
	twistWCov->twist.linear = ROSMessages::geometry_msgs::Vector3(linearT);
	twistWCov->twist.angular = ROSMessages::geometry_msgs::Vector3(angularT);
	
	// Set up the covariances	
	double covariance[36] = {0.03, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.03, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.03, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.03, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.03, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.03};
	poseWCov->covariance = TArray<double>(covariance, 36);
	twistWCov->covariance = TArray<double>(covariance, 36);
	
	// Populate the Odom message
	wheelOdomMessage->pose = *poseWCov;
	wheelOdomMessage->twist = *twistWCov;
	
	// Output our linear and angular velocity
	if(dt > 0){
		linearV = FVector(direction*FVector::Dist2D(position,oldPosition)/dt,0,0);
		angularV = (orientation.Vector() - oldOrientation.Vector())/dt;
		// Flip angularV to ENU convection
		float x = angularV.Y;
		float y = angularV.X;
		float z = -angularV.Z;
		angularV = FVector(x,y,z);
	}
	oldPosition = position;
	oldOrientation = orientation;
	
	WheelOdomTopic->Publish(wheelOdomMessage);
}


// Perfect odometry message function
void AROS_actor::perfectOdomMsg(const FVector &position, const FRotator &orientation, const FVector &linearT, const FVector &angularT, FString frame_id, int msgSeq)
{

	// Create an instance of our wheel Odom message
	TSharedPtr<ROSMessages::nav_msgs::Odometry> odomMessage(new ROSMessages::nav_msgs::Odometry());
	
	//-------------------Message header creation and population-----------//
	
	// Header(uint32 seq, FROSTime time, FString frame_id)
	odomMessage->header = ROSMessages::std_msgs::Header((uint32)msgSeq, FROSTime::Now(), frame_id);
	
	// No child frame
	//odomMessage->child_frame_id = '';
	
	// Create a pose instance
	TSharedPtr<ROSMessages::geometry_msgs::PoseWithCovariance> poseWCov(new ROSMessages::geometry_msgs::PoseWithCovariance());
	TSharedPtr<ROSMessages::geometry_msgs::Pose> pose(new ROSMessages::geometry_msgs::Pose());
	TSharedPtr<ROSMessages::geometry_msgs::Point> point(new ROSMessages::geometry_msgs::Point());
	TSharedPtr<ROSMessages::geometry_msgs::TwistWithCovariance> twistWCov(new ROSMessages::geometry_msgs::TwistWithCovariance());
	
	// Populating our Pose portion of Odom
	point->x = position.X;//x
	point->y = position.Y;//y
	point->z = position.Z;//z
	pose->position = *point;
	
	// Orientation needs converted to ENU
	float x = orientation.Quaternion().Y;
	float y = orientation.Quaternion().X;
	float z = -orientation.Quaternion().Z;
	float w = orientation.Quaternion().W;
	
	pose->orientation = ROSMessages::geometry_msgs::Quaternion(x,y,z,w);
	poseWCov->pose = *pose;
	
	// Populating our Twist portion of Odom
	twistWCov->twist.linear = ROSMessages::geometry_msgs::Vector3(linearT);
	twistWCov->twist.angular = ROSMessages::geometry_msgs::Vector3(angularT);
	
	// Set up the covariances	
	double covariance[36] = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
	poseWCov->covariance = TArray<double>(covariance, 36);
	
	// Twist is not perfect yet due to game time etc. so we need to tweak the covariances
	double TwCovariance[36] = {0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.03};
	twistWCov->covariance = TArray<double>(TwCovariance, 36);
	
	// Populate the Odom message
	odomMessage->pose = *poseWCov;
	odomMessage->twist = *twistWCov;
	
	// Publish our perfect odometry
	PerfectOdomTopic->Publish(odomMessage);
}


// pointCloud2 message function
void AROS_actor::pointCloud2Msg(const float &data, FString frame_id, int cloudSize, int cloudSeq)
{

	// Create an instance of our point cloud message
	TSharedPtr<ROSMessages::sensor_msgs::PointCloud2> PointCloud2Message(new ROSMessages::sensor_msgs::PointCloud2());
	
	//-------------------Message header creation and population-----------//
	
	
    // Create our data fields array
	namespace ptCld2 = ROSMessages::sensor_msgs;
	ptCld2::PointCloud2::PointField pointDataField[3] = {{"x",0,ptCld2::PointCloud2::PointField::EType::FLOAT32,1},
														{"y",4,ptCld2::PointCloud2::PointField::EType::FLOAT32,1},
														{"z",8,ptCld2::PointCloud2::PointField::EType::FLOAT32,1}};//,
														//{"intensity",16,ptCld2::PointCloud2::PointField::EType::FLOAT32,1},
														//{"ring",20,ptCld2::PointCloud2::PointField::EType::UINT16,1}};
	
	// Data fields
	PointCloud2Message->fields = TArray<ptCld2::PointCloud2::PointField>(pointDataField, 3);
	
	// Because the size of the array passed in is x followed by y followed by z. (i.e. data just concatenated)
	cloudSize = cloudSize/3;
	
	cloudSize = std::max((size_t)1,(size_t)cloudSize);
	
	// Is the data bigendian
	PointCloud2Message->is_bigendian = false;
	PointCloud2Message->point_step = 12;
	PointCloud2Message->row_step = (uint32)cloudSize*(PointCloud2Message->point_step);
	
	// Set the height and width of the message
	PointCloud2Message->height = 1;
	PointCloud2Message->width = (uint32)cloudSize;
	
	// True if there are no invalid points
	PointCloud2Message->is_dense = false;
	
	// Header(uint32 seq, FROSTime time, FString frame_id)
	PointCloud2Message->header = ROSMessages::std_msgs::Header((uint32)cloudSeq, FROSTime::Now(), frame_id);
	
	// Now apply data
	float *floatData = const_cast<float*>(&data);
	PointCloud2Message->data_ptr = reinterpret_cast<const uint8*>(floatData);

	PtCld2Topic->Publish(PointCloud2Message);
		
}

// pointCloud2 message function in static map frame
void AROS_actor::pointCloud2MsgSecond(const float &data, FString frame_id, int cloudSize, int cloudSeq)
{

	// Create an instance of our point cloud message
	TSharedPtr<ROSMessages::sensor_msgs::PointCloud2> PointCloud2Message(new ROSMessages::sensor_msgs::PointCloud2());
	
	//-------------------Message header creation and population-----------//
	
	
    // Create our data fields array
	namespace ptCld2 = ROSMessages::sensor_msgs;
	ptCld2::PointCloud2::PointField pointDataField[3] = {{"x",0,ptCld2::PointCloud2::PointField::EType::FLOAT32,1},
														{"y",4,ptCld2::PointCloud2::PointField::EType::FLOAT32,1},
														{"z",8,ptCld2::PointCloud2::PointField::EType::FLOAT32,1}};//,
														//{"intensity",16,ptCld2::PointCloud2::PointField::EType::FLOAT32,1},
														//{"ring",20,ptCld2::PointCloud2::PointField::EType::UINT16,1}};
	
	// Data fields
	PointCloud2Message->fields = TArray<ptCld2::PointCloud2::PointField>(pointDataField, 3);
	
	// Because the size of the array passed in is x followed by y followed by z. (i.e. data just concatenated)
	cloudSize = cloudSize/3;
	
	cloudSize = std::max((size_t)1,(size_t)cloudSize);
	
	// Is the data bigendian
	PointCloud2Message->is_bigendian = false;
	PointCloud2Message->point_step = 12;
	PointCloud2Message->row_step = (uint32)cloudSize*(PointCloud2Message->point_step);
	
	// Set the height and width of the message
	PointCloud2Message->height = 1;
	PointCloud2Message->width = (uint32)cloudSize;
	
	// True if there are no invalid points
	PointCloud2Message->is_dense = false;
	
	// Header(uint32 seq, FROSTime time, FString frame_id)
	PointCloud2Message->header = ROSMessages::std_msgs::Header((uint32)cloudSeq, FROSTime::Now(), frame_id);
	
	// Now apply data
	float *floatData = const_cast<float*>(&data);
	PointCloud2Message->data_ptr = reinterpret_cast<const uint8*>(floatData);

	PtCld2SecondTopic->Publish(PointCloud2Message);
		
}