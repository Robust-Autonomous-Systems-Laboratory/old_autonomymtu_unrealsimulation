// Fill out your copyright notice in the Description page of Project Settings.

// ROS Includes
#include "ROS_actor.h"

#include "ROSTime.h"
#include "Clock.h"
#include "ROSIntegration/Classes/RI/Topic.h"
#include "ROSIntegration/Classes/ROSIntegrationGameInstance.h"
#include "ROSIntegration/Public/std_msgs/String.h"
#include "ROSIntegration/Public/sensor_msgs/PointCloud2.h"
#include "ROSIntegration/Public/geometry_msgs/Twist.h"
#include "ROSIntegration/Public/geometry_msgs/Vector3.h"
#include "ROSIntegration/Public/nav_msgs/Odometry.h"
#include "ROSIntegration/Public/sensor_msgs/Imu.h"


// Sets default values
AROS_actor::AROS_actor()
{
 	// Set this actor to call Tick() every frame.  You can turn this off to improve performance if you don't need it.
	PrimaryActorTick.bCanEverTick = true;

}

// Called when the game starts or when spawned
void AROS_actor::BeginPlay()
{
	Super::BeginPlay();

}

// Called every frame
void AROS_actor::Tick(float DeltaTime)
{
	Super::Tick(DeltaTime);
	// Publish ROS clock
	rosTimeOutput();
	
}
	
// Use sim time?
void AROS_actor::simTime(bool useSimTime){ 
	FROSTime::SetUseSimTime(useSimTime);
}

// Output the ROS time to game
void AROS_actor::rosTimeOutput(){
	FROSTime tempTime = FROSTime::Now();

	UTopic *clockTopic = NewObject<UTopic>(UTopic::StaticClass());
	UROSIntegrationGameInstance* rosinst = Cast<UROSIntegrationGameInstance>(GetGameInstance());
	//void Init(UROSIntegrationCore *Ric, FString Topic, FString MessageType, int32 QueueSize = 10);
	clockTopic->Init(rosinst->ROSIntegrationCore, TEXT("/clock"), TEXT("rosgraph_msgs/Clock"), 1);

	//UE_LOG(LogROS, Warning, TEXT("Secs: %d nsecs: %d Game: %f"),FROSTime::Now()._Sec,FROSTime::Now()._NSec,GetGameInstance()->GetTimeSeconds(););
	
	// Create an instance of our gps Odom message
	TSharedPtr<ROSMessages::rosgraph_msgs::Clock> clockMessage(new ROSMessages::rosgraph_msgs::Clock(FROSTime::Now()));

	clockTopic->Publish(clockMessage);
}

		
// Activate our String Subscriber Function
void AROS_actor::twistMsgSub(FString TopicName){
	
	// Initialize a topic
	TwistTopic = NewObject<UTopic>(UTopic::StaticClass());
	UROSIntegrationGameInstance* rosinst = Cast<UROSIntegrationGameInstance>(GetGameInstance());
	TwistTopic->Init(rosinst->ROSIntegrationCore, TopicName, TEXT("geometry_msgs/Twist"),5);
	
	// Create a std::function callback object
	std::function<void(TSharedPtr<FROSBaseMsg>)> TwistCallback = [&](TSharedPtr<FROSBaseMsg> msg) -> void
	{
		auto Concrete = StaticCastSharedPtr<ROSMessages::geometry_msgs::Twist>(msg);
		if (Concrete.IsValid())
		{
			//UE_LOG(LogROS, Warning, TEXT("This is a workin'"));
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

// Activate our String Subscriber Function
void AROS_actor::imuMsgSub(FString TopicName){
	
	// Initialize a topic
	ImuTopic = NewObject<UTopic>(UTopic::StaticClass());
	UROSIntegrationGameInstance* rosinst = Cast<UROSIntegrationGameInstance>(GetGameInstance());
	ImuTopic->Init(rosinst->ROSIntegrationCore, TopicName, TEXT("sensor_msgs/Imu"),1);
	
	// Create a std::function callback object
	std::function<void(TSharedPtr<FROSBaseMsg>)> ImuCallback = [&](TSharedPtr<FROSBaseMsg> msg) -> void
	{
		auto Concrete = StaticCastSharedPtr<ROSMessages::sensor_msgs::Imu>(msg);
		if (Concrete.IsValid())
		{
			// UE_LOG(LogROS,Warning,TEXT("Quat: x:%f,y:%f,z:%f,w:%f"),
			// (*Concrete).orientation.x, (*Concrete).orientation.y, (*Concrete).orientation.z,(*Concrete).orientation.w);
			
			// UE_LOG(LogROS,Warning,TEXT("Cov: x:%f,y:%f,z:%f"),
			// (float)(*Concrete).orientation_covariance[0], (*Concrete).orientation_covariance[4], (*Concrete).orientation_covariance[8]);
			
			// UE_LOG(LogROS,Warning,TEXT("Ang: x:%f,y:%f,z:%f"),
			// (*Concrete).angular_velocity.x, (*Concrete).angular_velocity.y, (*Concrete).angular_velocity.z);
			
			// UE_LOG(LogROS,Warning,TEXT("Cov: x:%f,y:%f,z:%f"),
			// (float)(*Concrete).angular_velocity_covariance[0], (*Concrete).angular_velocity_covariance[4], (*Concrete).angular_velocity_covariance[8]);
			
			// UE_LOG(LogROS,Warning,TEXT("Lin: x:%f,y:%f,z:%f"),
			// (*Concrete).linear_acceleration.x, (*Concrete).linear_acceleration.y, (*Concrete).linear_acceleration.z);
			
			// UE_LOG(LogROS,Warning,TEXT("Cov: x:%f,y:%f,z:%f"),
			// (float)(*Concrete).linear_acceleration_covariance[0], (*Concrete).linear_acceleration_covariance[4], (*Concrete).linear_acceleration_covariance[8]);
	
		}
		return;
	};
	
	// Subscribe to the topic
    ImuTopic->Subscribe(ImuCallback);
}



// IMU message function
void AROS_actor::imuMsg(const FVector &accel, const FVector &angular, const FRotator &orient,FString TopicName, FString frame_id, int msgSeq)
{

	UTopic *imuTopic = NewObject<UTopic>(UTopic::StaticClass());
	UROSIntegrationGameInstance* rosinst = Cast<UROSIntegrationGameInstance>(GetGameInstance());
	//void Init(UROSIntegrationCore *Ric, FString Topic, FString MessageType, int32 QueueSize = 10);
	imuTopic->Init(rosinst->ROSIntegrationCore, TopicName, TEXT("sensor_msgs/Imu"), 1);
	
	// (Optional) Advertise the topic
	//imuTopic->Advertise();

	// Create an instance of our gps Odom message
	TSharedPtr<ROSMessages::sensor_msgs::Imu> imuMessage(new ROSMessages::sensor_msgs::Imu());
	
	//-------------------Message header creation and population-----------//
	
	// Create a header instance
	TSharedPtr<ROSMessages::std_msgs::Header> localHeader(new ROSMessages::std_msgs::Header((uint32)msgSeq, FROSTime::Now(), frame_id));
	
	// Header(uint32 seq, FROSTime time, FString frame_id)
	imuMessage->header = *localHeader;
	
	// Create a pose instance
	TSharedPtr<ROSMessages::geometry_msgs::Quaternion> qOrient(new ROSMessages::geometry_msgs::Quaternion(orient.Quaternion()));
	TSharedPtr<ROSMessages::geometry_msgs::Vector3> angVel(new ROSMessages::geometry_msgs::Vector3(angular));
	TSharedPtr<ROSMessages::geometry_msgs::Vector3> linAccel(new ROSMessages::geometry_msgs::Vector3(accel));

	// Populate the message
	imuMessage->orientation = *qOrient;
	imuMessage->angular_velocity = *angVel;
	imuMessage->linear_acceleration = *linAccel;
	
	// Set up the covariances	
	double covariance[9] = {0.01, 0.0, 0.0, 0.0, 0.01, 0.0, 0.0, 0.0, 0.01};
	imuMessage->orientation_covariance = TArray<double>(covariance, 9);
	imuMessage->angular_velocity_covariance = TArray<double>(covariance, 9);
	imuMessage->linear_acceleration_covariance = TArray<double>(covariance, 9);
	
	imuTopic->Publish(imuMessage);
	
}

// GPS odometry message function <-- Still needs updated to attach only once, maybe...
void AROS_actor::gpsOdomMsg(const FVector &position, FString TopicName, FString frame_id, int msgSeq)
{

	UTopic *gpsTopic = NewObject<UTopic>(UTopic::StaticClass());
	UROSIntegrationGameInstance* rosinst = Cast<UROSIntegrationGameInstance>(GetGameInstance());
	//void Init(UROSIntegrationCore *Ric, FString Topic, FString MessageType, int32 QueueSize = 10);
	gpsTopic->Init(rosinst->ROSIntegrationCore, TopicName, TEXT("nav_msgs/Odometry"), 1);
	
	// (Optional) Advertise the topic
	gpsTopic->Advertise();

	// Create an instance of our gps Odom message
	TSharedPtr<ROSMessages::nav_msgs::Odometry> gpsOdomMessage(new ROSMessages::nav_msgs::Odometry());
	
	//-------------------Message header creation and population-----------//
	
	// Create a header instance
	TSharedPtr<ROSMessages::std_msgs::Header> localHeader(new ROSMessages::std_msgs::Header((uint32)msgSeq, FROSTime::Now(), frame_id));
	
	// Header(uint32 seq, FROSTime time, FString frame_id)
	gpsOdomMessage->header = *localHeader;
	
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
	

	gpsTopic->Publish(gpsOdomMessage);
}

// Wheel odometry message function
void AROS_actor::wheelOdomMsg(const FVector &position, const FQuat &orientation, const FVector &linearT, const FVector &angularT, FString TopicName, FString frame_id, int msgSeq)
{

	UTopic *odomTopic = NewObject<UTopic>(UTopic::StaticClass());
	UROSIntegrationGameInstance* rosinst = Cast<UROSIntegrationGameInstance>(GetGameInstance());
	//void Init(UROSIntegrationCore *Ric, FString Topic, FString MessageType, int32 QueueSize = 10);
	odomTopic->Init(rosinst->ROSIntegrationCore, TopicName, TEXT("nav_msgs/Odometry"), 1);
	
	// (Optional) Advertise the topic
	odomTopic->Advertise();

	// Create an instance of our gps Odom message
	TSharedPtr<ROSMessages::nav_msgs::Odometry> wheelOdomMessage(new ROSMessages::nav_msgs::Odometry());
	
	//-------------------Message header creation and population-----------//
	
	// Create a header instance
	TSharedPtr<ROSMessages::std_msgs::Header> localHeader(new ROSMessages::std_msgs::Header((uint32)msgSeq, FROSTime::Now(), frame_id));
	
	// Header(uint32 seq, FROSTime time, FString frame_id)
	wheelOdomMessage->header = *localHeader;
	
	// No child frame
	//wheelOdomMessage->child_frame_id = '';
	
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
	pose->orientation = ROSMessages::geometry_msgs::Quaternion(orientation);
	poseWCov->pose = *pose;
	
	// Populating our Twist portion of Odom
	twistWCov->twist.linear = ROSMessages::geometry_msgs::Vector3(linearT);
	twistWCov->twist.angular = ROSMessages::geometry_msgs::Vector3(angularT);
	
	// Set up the covariances	
	double covariance[36] = {0.001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.001, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.03};
	poseWCov->covariance = TArray<double>(covariance, 36);
	twistWCov->covariance = TArray<double>(covariance, 36);
	
	// Populate the Odom message
	wheelOdomMessage->pose = *poseWCov;
	wheelOdomMessage->twist = *twistWCov;
	

	odomTopic->Publish(wheelOdomMessage);
}



// pointCloud2 message function <-- Still needs updated to attach only once
void AROS_actor::pointCloud2Msg(const float &data, FString TopicName, FString frame_id, int cloudSize, int cloudSeq)
{

	UTopic *ptCld2Topic = NewObject<UTopic>(UTopic::StaticClass());
	UROSIntegrationGameInstance* rosinst = Cast<UROSIntegrationGameInstance>(GetGameInstance());
	//void Init(UROSIntegrationCore *Ric, FString Topic, FString MessageType, int32 QueueSize = 10);
	ptCld2Topic->Init(rosinst->ROSIntegrationCore, TopicName, TEXT("sensor_msgs/PointCloud2"), 1);
	
	// (Optional) Advertise the topic
	ptCld2Topic->Advertise();

	// Create an instance of our point cloud message
	TSharedPtr<ROSMessages::sensor_msgs::PointCloud2> PointCloud2Message(new ROSMessages::sensor_msgs::PointCloud2());
	
	//-------------------Message header creation and population-----------//
	
	// Create a header instance
	TSharedPtr<ROSMessages::std_msgs::Header> localHeader(new ROSMessages::std_msgs::Header((uint32)cloudSeq, FROSTime::Now(), frame_id));
	
	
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
	PointCloud2Message->header = *localHeader;
	
	// Now apply data
	float *floatData = const_cast<float*>(&data);
	PointCloud2Message->data_ptr = reinterpret_cast<const uint8*>(floatData);

	ptCld2Topic->Publish(PointCloud2Message);
		
}